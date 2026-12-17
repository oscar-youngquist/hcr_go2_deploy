#include "hardpact/core.hpp"
#include <yaml-cpp/yaml.h>
#include <openssl/sha.h>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
namespace hardpact {
namespace {
// Hash during startup, never in the control loop. Streaming binary reads keep
// memory bounded independently of file size and preserve the exact file bytes.
std::string digest(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) throw std::runtime_error("Missing handoff file: " + path.string());
    SHA256_CTX ctx; SHA256_Init(&ctx);
    std::array<char,16384> buffer{};
    while(in) { in.read(buffer.data(),buffer.size()); SHA256_Update(&ctx,buffer.data(),in.gcount()); }
    unsigned char bytes[SHA256_DIGEST_LENGTH]; SHA256_Final(bytes,&ctx);
    std::ostringstream out;
    for(auto b:bytes) out<<std::hex<<std::setfill('0')<<std::setw(2)<<int(b);
    return out.str();
}
V12 vector(const YAML::Node& node) {
    if(node.size()!=12) throw std::runtime_error("Expected 12 joint limits");
    V12 v; for(int i=0;i<12;++i) v[i]=node[i].as<double>(); return v;
}
}
void verifyBundle(const std::string& root) {
    const std::filesystem::path path(root);
    // Pin the manifest itself before trusting any per-file checksum. Otherwise
    // replacing a model and editing its adjacent checksum list would silently
    // redefine the numerical contract. JSON is parsed with the existing YAML
    // dependency, which supports these JSON documents.
    // These exports share mechanics/QP settings; RSS adds nominal-torque decoder
    // conditioning, dispatched by the neural controller's method schema. Pin each
    // complete manifest independently; accepting new weights never disables
    // per-file integrity checks or changes the default checkpoint selection.
    const auto manifest=digest(path/"SHA256.json");
    if(manifest!="9d0d0950bf16650dd3a987e5bd7e6350527747b41c391f665cdc11be6bd41ce5" &&
       manifest!="a24042ed725447833110af2523b9f141e3747e59fc89631f1fe72f35e56c7e63" &&
       manifest!="67c6d72b66d76622d74c88a2fd41af06d44c8f0be0d8e6c50791a7dbb791f1f3")
        throw std::runtime_error("Not a pinned HardPACT checksum manifest");
    for(const auto& item:YAML::LoadFile((path/"SHA256.json").string())) {
        const auto name=item.first.as<std::string>();
        if(digest(path/name)!=item.second.as<std::string>()) throw std::runtime_error("Handoff checksum mismatch: "+name);
    }
}
Settings::Settings(const std::string& bundle) {
    verifyBundle(bundle);
    // The application YAML chooses transport, gains and the bundle location.
    // Mathematical weights, normalization, limits and rollout acceptance come
    // solely from this verified export, not contemporary training defaults.
    auto c=YAML::LoadFile(bundle+"/qp_settings.json");
    auto l=YAML::LoadFile(bundle+"/joint_limits.json");
    qmin=vector(l["lower"]); qmax=vector(l["upper"]); vmax=vector(l["velocity"]); limits=vector(l["effort"]);
    for(int i=0;i<12;++i) {
        if(l["order"][i].as<std::string>()!=joints[i]) throw std::runtime_error("Handoff joint order mismatch");
        caps[i]=c[i%3==0?"execution_correction_hip_limit_nm":i%3==1?"execution_correction_thigh_limit_nm":"execution_correction_calf_limit_nm"].as<double>();
    }
    // These values intentionally bypass curricula and deprecated aliases. In
    // particular, retain rollout_feasibility_tolerance even though arithmetic is
    // double; the generic training float64 tolerance is a different setting.
#define READ(member,key) member=c[key].as<double>()
    READ(torque_weight,"torque_tracking_weight"); READ(force_weight,"force_tracking_weight");
    READ(contact_weight,"contact_acceleration_weight"); READ(attitude_weight,"attitude_weight"); READ(height_weight,"height_weight");
    READ(planar_weight,"planar_velocity_weight"); READ(yaw_weight,"yaw_rate_weight");
    READ(torque_scale,"torque_scale_nm"); READ(force_scale,"force_scale_n"); READ(contact_scale,"contact_acceleration_scale_m_s2");
    READ(attitude_scale,"attitude_acceleration_scale_rad_s2"); READ(height_scale,"height_acceleration_scale");
    READ(planar_scale,"planar_velocity_scale_m_s"); READ(yaw_scale,"yaw_rate_scale_rad_s");
    READ(height_target,"height_target"); READ(height_kp,"height_kp"); READ(height_kd,"height_kd");
    READ(attitude_kp,"attitude_kp"); READ(attitude_kd,"attitude_kd"); READ(horizon,"qp_velocity_objective_horizon_s");
    READ(beta,"position_integration_coefficient"); READ(friction,"friction_coefficient"); READ(threshold,"contact_threshold");
    READ(regularization,"q_regularization"); READ(slack_weight,"soft_joint_recovery_weight");
    READ(slack_scale,"soft_joint_recovery_scale_rad_s2"); READ(feasibility,"rollout_feasibility_tolerance");
#undef READ
    // This port implements the 92/104-row endpoint-torque schema, without
    // torque-rate constraints or rate slack. Reject incompatible contracts.
    if(c["torque_rate_constraint_weight"].as<double>()!=0 || !c["endpoint_torque_constraints"].as<bool>())
        throw std::runtime_error("Unsupported constraint contract");
}
V12 boundedNominal(const V12& requested,const V12& limits) {
    V12 r; for(int i=0;i<12;++i) r[i]=std::clamp(std::isfinite(requested[i])?requested[i]:0.,-limits[i],limits[i]); return r;
}
// Apply alpha=1 at every substep. Caps are differences from the CURRENT
// bounded nominal torque, never accumulated corrections or slew-rate limits.
// Clipping an accepted QP correction can change its joint/endpoint feasibility;
// the solver's candidate certificate does not transfer to this executed torque.
V12 execute(const Settings& s,const V12& nominal,const Result& r) {
    // Fallback is already the selected deterministic command. Blending it as
    // though it were a certified correction would change fallback semantics.
    if(r.stage==2) return boundedNominal(r.torque,s.limits);
    return boundedNominal(nominal+(r.torque-nominal).cwiseMax(-s.caps).cwiseMin(s.caps),s.limits);
}
// selected = physical_PD + (motor*ff_weight)*FF_command. Rearranging this
// equation removes current physical PD once and divides by the FF branch gain
// once. Negative finite gains are algebraically allowed; gains near zero are
// explicitly unsupported instead of silently claiming torque reconstruction.
V12 reconstructFF(const V12& selected,const V12& pd,const V12& motor_ff) {
    if(!selected.allFinite()||!pd.allFinite()||!motor_ff.allFinite()||(motor_ff.array().abs()<=1e-9).any())
        throw std::runtime_error("Cannot reconstruct FF with nonfinite input or zero effective FF gain");
    return (selected-pd).cwiseQuotient(motor_ff);
}
}
