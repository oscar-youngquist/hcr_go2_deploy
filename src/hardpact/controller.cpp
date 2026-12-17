#include "hardpact_controller.hpp"
#include <torch/script.h>
#include <ATen/Parallel.h>
#include <yaml-cpp/yaml.h>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <stdexcept>
namespace unitree::common {
namespace {
using Clock=std::chrono::steady_clock;
double micros(Clock::time_point start) {return std::chrono::duration<double,std::micro>(Clock::now()-start).count();}
// Export tensors stay float32, contiguous, and CPU-resident. The conversion to
// double happens at the mechanics boundary; it does not change neural inputs.
template<size_t N> void put(torch::Tensor& target,const std::array<float,N>& a) {std::memcpy(target.data_ptr<float>(),a.data(),N*sizeof(float));}
hardpact::V12 v12(torch::Tensor tensor) {return Eigen::Map<Eigen::Matrix<float,12,1>>(tensor.contiguous().data_ptr<float>()).cast<double>();}
}
// Owned exclusively by the control thread. Keeping Torch behind Impl avoids
// exposing LibTorch headers in the shared bridge and native mechanics tests.
struct HardPACTController::Impl {
    std::string config,bundle;
    std::unique_ptr<hardpact::Settings> settings;
    std::unique_ptr<hardpact::Dynamics> dynamics;
    hardpact::Solver solver;
    hardpact::Problem primary,recovery{true};
    hardpact::Input input;
    torch::jit::Module policy;
    // 20 observations x 57 values, plus the export's 24 issued action values
    // and 12 previous completed-substep torques. History advances only at 50 Hz.
    torch::Tensor history=torch::zeros({1,1140}),previous_action=torch::zeros({1,24}),previous_total=torch::zeros({1,12});
    torch::Tensor q=torch::zeros({1,12}),qd=torch::zeros({1,12}),command=torch::zeros({1,3}),gravity=torch::zeros({1,3}),omega=torch::zeros({1,3});
    // RSS v3 conditions GRF on initial bounded nominal PD+FF as well as previous
    // executed torque. These float32 buffers use physical wire gains, with no
    // simulated strength/feedback multiplier. They are never QP corrections.
    torch::Tensor kp=torch::zeros({1,12}),kd=torch::zeros({1,12}),limits=torch::zeros({1,12}),unity=torch::ones({1,12});
    // Held neural predictions are in the export's frames: GRF/wrench are yaw
    // aligned, explicit velocity is body aligned. Re-express them using the
    // fresh orientation each substep without rerunning the network.
    torch::Tensor explicit_state,grf_yaw,wrench_yaw;
    hardpact::V12 target=hardpact::V12::Zero(),nominal_ff=hardpact::V12::Zero();
    BasicRobotInterface state;
    bool qp_enabled=true,have_prediction=false,physics_with_nominal=false;
    Diagnostics diag;
    explicit Impl(std::string path):config(std::move(path)){}
};
HardPACTController::HardPACTController(const std::string& config):impl_(std::make_unique<Impl>(config)){}
HardPACTController::~HardPACTController()=default;
void HardPACTController::loadParam() {
    auto& t=*impl_;auto cfg=YAML::LoadFile(t.config);
    auto path=std::filesystem::path(cfg["hardpact_bundle"].as<std::string>());
    if(path.is_relative()) path=std::filesystem::absolute(t.config).parent_path()/path;
    t.bundle=path.lexically_normal().string();
    // Settings verifies the pinned bundle before constructing nominal rigid
    // body dynamics. Only the explicitly configurable height reference below
    // overrides an export default; QP weights/scales/limits remain pinned.
    t.settings=std::make_unique<hardpact::Settings>(t.bundle);
    if(cfg["hardpact_height_target"]) {
        const double height=cfg["hardpact_height_target"].as<double>();
        if(!std::isfinite(height)||height<=0)
            throw std::runtime_error("hardpact_height_target must be finite and positive (meters)");
        // Desired terrain-relative torso height, not the learned current-height
        // input. Both primary and recovery use this shared objective reference.
        // Read once at startup; omission retains the verified bundle's default.
        t.settings->height_target=height;
    }
    t.dynamics=std::make_unique<hardpact::Dynamics>(t.bundle+"/go2.urdf");
    dt=hardpact::substep;
    if(std::abs(cfg["dt"].as<double>()-hardpact::substep)>1e-8) throw std::runtime_error("HardPACT requires a 5 ms bridge period");
    stand_kp=cfg["stand_kp"].as<float>();stand_kd=cfg["stand_kd"].as<float>();
    ctrl_kp=cfg["ctrl_kp"].as<float>();ctrl_kd=cfg["ctrl_kd"].as<float>();
    if(!std::isfinite(ctrl_kp)||!std::isfinite(ctrl_kd)||ctrl_kp<0||ctrl_kd<0) throw std::runtime_error("Invalid physical Unitree gains");
    t.input.kp.setConstant(ctrl_kp);t.input.kd.setConstant(ctrl_kd);
    t.kp.fill_(ctrl_kp);t.kd.fill_(ctrl_kd);
    for(int i=0;i<12;++i) {
        // Export buffers specify identical front/rear thigh defaults.
        stand_pos[i]=i%3==0?(i/3%2==0?-.1f:.1f):i%3==1?.8f:-1.5f;
        sit_pos[i]=cfg["sit_pos"][i].as<float>();
        // Expose limits to the bridge/fallback. These are QP envelopes, not
        // an instruction to clip the policy's nominal position targets.
        jpos_lim_min[i]=t.settings->qmin[i];jpos_lim_max[i]=t.settings->qmax[i];jtau_lim[i]=t.settings->limits[i];
        t.limits.data_ptr<float>()[i]=jtau_lim[i];
    }
    t.qp_enabled=cfg["hardpact_qp_enabled"]?cfg["hardpact_qp_enabled"].as<bool>():true;
}
void HardPACTController::loadPolicy() {
    at::set_num_threads(1); // one CPU inference worker; no Python/CUDA boundary
    auto& t=*impl_;t.policy=torch::jit::load(t.bundle+"/policy.pt");t.policy.eval();
    // Inspect once, before priming. The verified Nov29/liquid exports take
    // three tensors; RSS schema 20 takes a fourth current-nominal torque tensor.
    // Argument counts include TorchScript's self. Never guess by filename or
    // catch an inference exception and silently retry with different semantics.
    const auto& args=t.policy.get_method("physics").function().getSchema().arguments();
    if(args.size()!=4&&args.size()!=5) throw std::runtime_error("Unsupported HardPACT physics schema");
    t.physics_with_nominal=args.size()==5;
    if(t.physics_with_nominal&&args.back().name()!="current_nominal_total_nm")
        throw std::runtime_error("Unsupported HardPACT fourth physics input");
    // Prime JIT execution before commands can leave the bridge. No history update.
    for(int i=0;i<8;++i) DummyCalculate();
}
void HardPACTController::prepareControlThread() {
    // OpenMP/MKL thread limits are local to the calling OS thread. Setting
    // them in loadPolicy() on main does not configure the Unitree recurrent
    // worker. Small exported tensor operations can reach BLAS before ATen's
    // lazy parallel initialization, causing repeated, expensive multithreaded
    // inference. Apply the configured one-thread limit on the actual owner.
    // This hook runs BEFORE the bridge enables publication, not as an exempt
    // first control update. Subsequent updates use the configured time budget.
    at::init_num_threads();
    for(int i=0;i<8;++i) DummyCalculate();
}
void HardPACTController::DummyCalculate() {
    torch::InferenceMode guard;auto& t=*impl_;
    auto output=t.policy.forward({torch::zeros({1,57}),torch::zeros({1,1140})}).toTuple();
    auto action=t.policy.get_method("action_commands")({output->elements()[0]}).toTuple();
    if(t.physics_with_nominal) {
        auto nominal=t.policy.get_method("nominal")({action->elements()[1],action->elements()[2],t.q,t.qd,
            t.kp,t.kd,t.unity,t.unity,t.unity,t.limits}).toTuple();
        t.policy.get_method("physics")({output->elements()[1],output->elements()[2],torch::zeros({1,12}),nominal->elements()[2]});
    } else t.policy.get_method("physics")({output->elements()[1],output->elements()[2],torch::zeros({1,12})});
    auto obs=t.policy.get_method("observation")({t.command,t.gravity,t.omega,t.q,t.qd,t.previous_action}).toTuple();
    // Exercise the exported method without retaining its returned history.
    // Priming must not consume a real observation or change the reset phase.
    t.policy.get_method("append_history")({t.history,obs->elements()[1]});
}
// Reset all rollout memory together: history, issued action, torque feedback,
// both solver seeds, and the 50 Hz phase. InferenceMode permits in-place reset
// of tensors previously produced under the inference guard.
void HardPACTController::reset(BasicRobotInterface&,Gamepad&) {
    torch::InferenceMode guard;
    auto& t=*impl_;t.history.zero_();t.previous_action.zero_();t.previous_total.zero_();
    t.solver.reset();t.have_prediction=false;t.diag=Diagnostics{};
    t.target.setZero();t.nominal_ff.setZero();jpos_des=stand_pos;jvel_des.fill(0);jtau_des.fill(0);
}
void HardPACTController::GetInput(BasicRobotInterface& robot,Gamepad& pad) {
    auto& t=*impl_;t.state=robot;
    // Gamepad scaling is already applied by the bridge. The export expects
    // forward m/s, left m/s, counterclockwise yaw rad/s, in that order.
    const std::array<float,3> cmd{pad.ly,-pad.lx,-pad.rx};robot.cmd=cmd;
    put(t.command,cmd);put(t.q,robot.jpos);put(t.qd,robot.jvel);put(t.omega,robot.gyro);
    // LowState is wxyz body->world. Normalize once, then derive gravity from
    // that SAME orientation instead of relying on potentially unnormalized IMU gravity.
    Eigen::Quaterniond rotation(robot.quat[0],robot.quat[1],robot.quat[2],robot.quat[3]);
    if(!rotation.coeffs().allFinite()||rotation.norm()<1e-6) throw std::runtime_error("Invalid IMU quaternion");
    t.input.orientation=rotation.normalized();
    Eigen::Vector3d down=t.input.orientation.conjugate()*(-Eigen::Vector3d::UnitZ());
    for(int i=0;i<3;++i) {
        t.gravity.data_ptr<float>()[i]=down[i];t.input.command[i]=cmd[i];
        t.input.omega_body[i]=robot.gyro[i];
    }
    for(int i=0;i<12;++i) {t.input.q[i]=robot.jpos[i];t.input.qd[i]=robot.jvel[i];}
    // KF outputs are diagnostic only. Linear velocity is populated from the
    // held neural prediction in Calculate(), after the first policy update.
    if(!t.input.q.allFinite()||!t.input.qd.allFinite()||!t.input.omega_body.allFinite()||!t.input.command.allFinite())
        throw std::runtime_error("Nonfinite HardPACT sensor/command snapshot");
    // Hardware supplies reconstructed saturated PD+FF from the preceding
    // command at the latest sensor snapshot. It is NOT tau_est and is not an
    // assertion of measured motor torque. Simulation may provide actual total.
    // Ignore pre-reset torque on the first policy call, matching the export's
    // zero-initialized rollout memory even if the robot was already standing.
    if(t.have_prediction) put(t.previous_total,robot.completed_total_torque);
}
void HardPACTController::Calculate() {
    torch::InferenceMode guard;auto& t=*impl_;const auto start=Clock::now();
    t.diag.inference_us=0;
    t.diag.deadline_nominal=false;
    // Run observation/history, actor, explicit state, GRF and wrench together
    // every fourth substep. Targets and nominal FF remain held in between;
    // PD, dynamics, QP and FF reconstruction below always use the new state.
    if(t.diag.substeps%4==0) {
        const auto infer=Clock::now();
        // Export ordering (half-open offsets): command[0:3], body gravity[3:6],
        // body gyro[6:9], q-default_q[9:21], qd[21:33], prior issued action[33:57].
        // It applies scales [1,1,.25] to command, .25 to gyro, 1 to q offset,
        // and .05 to qd, then clips only the current observation to +/-100.
        // Keeping this in the exported method prevents a parallel C++ layout.
        auto observation=t.policy.get_method("observation")({t.command,t.gravity,t.omega,t.q,t.qd,t.previous_action}).toTuple();
        // observation returns (clipped_current, raw_current). Training appends
        // the UNCLIPPED observation before evaluating forward on the new history.
        t.history=t.policy.get_method("append_history")({t.history,observation->elements()[1]}).toTensor();
        auto neural=t.policy.forward({observation->elements()[0],t.history}).toTuple();
        t.explicit_state=neural->elements()[2].toTensor();
        auto action=t.policy.get_method("action_commands")({neural->elements()[0]}).toTuple();
        // Keep the clipped, dimensionless issued action for the next observation.
        // action_commands clamps it to +/-50, then forms q*=default_q+.25*a_pos
        // and nominal FF=10*a_ff Nm. Do not feed back QP torque as actor action
        // or add DACT's extra position/FF clipping after action_commands.
        t.previous_action=action->elements()[0].toTensor();
        t.target=v12(action->elements()[1].toTensor());t.nominal_ff=v12(action->elements()[2].toTensor());
        // Select the new action BEFORE v3 physics. Deployment adds no artificial
        // training delay, so this target/FF pair is the command being executed.
        // Evaluate the export's float32 nominal helper at the interval's initial
        // q/qd, including physical PD and actuator saturation exactly once. Only
        // GRF uses this extra input; the exported wrench head ignores it.
        std::vector<torch::jit::IValue> inputs{neural->elements()[1],t.explicit_state,t.previous_total};
        if(t.physics_with_nominal) {
            auto nominal=t.policy.get_method("nominal")({action->elements()[1],action->elements()[2],t.q,t.qd,
                t.kp,t.kd,t.unity,t.unity,t.unity,t.limits}).toTuple();
            inputs.push_back(nominal->elements()[2]);
            t.diag.decoder_nominal_total=v12(nominal->elements()[2].toTensor());
        }
        // Previous torque is the LAST completed substep, zero on reset. Decode
        // once at 50 Hz and hold both conditioning values/predictions for all
        // four QPs; fresh substep PD below must NOT recondition this decoder.
        auto physics=t.policy.get_method("physics")(inputs).toTuple();
        t.grf_yaw=physics->elements()[0].toTensor();t.wrench_yaw=physics->elements()[2].toTensor();
        t.diag.decoder_previous_total=v12(t.previous_total);
        t.diag.predicted_grf_yaw=v12(t.grf_yaw.reshape({1,12}));
        if(!t.target.allFinite()||!t.nominal_ff.allFinite()||!t.explicit_state.isfinite().all().item<bool>()||!t.grf_yaw.isfinite().all().item<bool>()||!t.wrench_yaw.isfinite().all().item<bool>())
            throw std::runtime_error("Nonfinite HardPACT prediction");
        t.have_prediction=true;++t.diag.policy_updates;t.diag.inference_us=micros(infer);
    }
    // Forces and both wrench triplets rotate from yaw-local to world axes.
    // The wrench moment stays about the base origin: this is a pure rotation,
    // not a spatial-force translation to a different reference point.
    auto& in=t.input;const auto R=in.orientation.toRotationMatrix();
    const double yaw=std::atan2(R(1,0),R(0,0));const Eigen::Matrix3d yawR=Eigen::AngleAxisd(yaw,Eigen::Vector3d::UnitZ()).toRotationMatrix();
    for(int f=0;f<4;++f) {
        in.force.segment<3>(3*f)=yawR*Eigen::Map<Eigen::Vector3f>(t.grf_yaw.data_ptr<float>()+3*f).cast<double>();
        in.contact[f]=t.explicit_state.data_ptr<float>()[3+f];
    }
    for(int i=0;i<2;++i) in.wrench.segment<3>(3*i)=yawR*Eigen::Map<Eigen::Vector3f>(t.wrench_yaw.data_ptr<float>()+3*i).cast<double>();
    // The learned height and contact probabilities retain export semantics.
    // The learned BODY linear velocity supplies BOTH floating-base dynamics /
    // planar tracking and height damping. Hold body components across the four
    // 5 ms substeps; rotate into WORLD with the current IMU attitude each time.
    // Gyro and joint rates remain fresh sensor inputs. KF velocity never enters
    // the controller, even when enabled for independent diagnostic comparison.
    // explicit[:3] is observation-scaled velocity; this pinned bundle's
    // lin_vel scale is exactly 1.0, so no additional unscaling is needed here.
    in.velocity_body=Eigen::Map<Eigen::Vector3f>(t.explicit_state.data_ptr<float>()).cast<double>();
    in.estimated_velocity_world=R*in.velocity_body;in.height=t.explicit_state.data_ptr<float>()[11];
    t.diag.neural_velocity_body=in.velocity_body;
    // Pinocchio q = [world_xyz, quaternion_xyzw, canonical_joints], while v =
    // [body_linear, body_angular, canonical_joint_rates]. Absolute translation
    // is arbitrary for these nominal dynamics and world-aligned frame-origin
    // Jacobians; learned relative height enters the objective independently.
    hardpact::Q19 q; q.head<3>().setZero();q.segment<4>(3)=in.orientation.coeffs();q.tail<12>()=in.q;
    hardpact::V18 v;v.head<3>()=in.velocity_body;v.segment<3>(3)=in.omega_body;v.tail<12>()=in.qd;
    // Recompute physical PD at each 5 ms sample using the held target. The
    // bounded nominal total is both the correction reference and fallback;
    // no correction from an earlier substep is accumulated into this value.
    const hardpact::V12 pd=in.kp.cwiseProduct(t.target-in.q)-in.kd.cwiseProduct(in.qd);
    t.diag.requested_total=pd+t.nominal_ff;in.nominal=hardpact::boundedNominal(t.diag.requested_total,t.settings->limits);
    auto stamp=Clock::now();t.dynamics->compute(q,v,in.mechanics);t.diag.dynamics_us=micros(stamp);
    stamp=Clock::now();hardpact::assemble(*t.settings,in,t.primary,t.recovery);t.diag.assembly_us=micros(stamp);
    if(t.qp_enabled) t.diag.result=t.solver.solve(*t.settings,in,t.primary,t.recovery);
    // QP-off still exercises identical inference, mechanics and assembly.
    // Stage 2 here labels the deliberate nominal baseline, not a solver error.
    else {t.diag.result=hardpact::Result{};t.diag.result.torque=in.nominal;}
    t.diag.selected_total=hardpact::execute(*t.settings,in.nominal,t.diag.result);
    // Unitree kp/kd/tau are physical Nm/rad, Nm/(rad/s), Nm. The wire has no
    // separate motor multiplier. No target clipping, torque allocation or accumulation.
    // tau_wire = tau_selected - PD_current, with unity physical FF gain.
    // Thus fresh-state Unitree PD+FF reconstructs the selected total at this
    // snapshot, while retaining the nominal target and its inter-sample PD.
    const hardpact::V12 ff=hardpact::reconstructFF(t.diag.selected_total,pd,hardpact::V12::Ones());
    for(int i=0;i<12;++i) {jpos_des[i]=t.target[i];jvel_des[i]=0;jtau_des[i]=ff[i];}
    ++t.diag.substeps;t.diag.total_us=micros(start);
}
bool HardPACTController::useNominalFallback() {
    auto& t=*impl_;const auto& in=t.input;
    if(!t.have_prediction||!in.nominal.allFinite()) return false;
    // Keep the actor's held position target. Remove the QP correction entirely:
    // total = actuator-bounded (physical PD + nominal actor FF), evaluated at
    // the same sensor snapshot as this update. Reconstruct wire FF once; do not
    // reuse the corrected FF, accumulate corrections, or advance neural history.
    const hardpact::V12 pd=in.kp.cwiseProduct(t.target-in.q)-in.kd.cwiseProduct(in.qd);
    const hardpact::V12 ff=in.nominal-pd;
    if(!ff.allFinite()) return false;
    std::array<float,12> wire{};
    for(int i=0;i<12;++i) {wire[i]=ff[i];if(!std::isfinite(wire[i])) return false;}
    jtau_des=wire;t.diag.selected_total=in.nominal;t.diag.deadline_nominal=true;
    // Preserve candidate QP diagnostics/timing for inspection. Their certificate
    // does not describe the nominal command selected here.
    return true;
}
std::vector<float> HardPACTController::GetLog() {return {float(impl_->diag.result.stage),float(impl_->diag.result.residual),float(impl_->diag.total_us)};}
const HardPACTController::Diagnostics& HardPACTController::diagnostics() const {return impl_->diag;}
void HardPACTController::setQPEnabled(bool enabled) {impl_->qp_enabled=enabled;impl_->solver.reset();}
}
