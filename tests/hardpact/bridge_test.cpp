#include "HardwareBridge.hpp"
#include "fixtures.hpp"
#include "conversion.hpp"
#include "command_watchdog.hpp"
using namespace hardpact::test;
using Packet=unitree_go::msg::dds_::LowCmd_;
// Call the production commit path with a synthetic start time. No test-only
// sleep, solver option or fault-injection branch is added to runtime control.
struct HardwareBridgeTestAccess {
    static void late(HardwareBridge& bridge,int64_t started) {bridge.CommitControl(started);}
    static void arrivalRace(HardwareBridge& b,const unitree_go::msg::dds_::LowState_& sample,int64_t early_now) {
        b.LowStateMessageHandler(&sample);
        const auto sensor=b.last_lowstate_time_ns.load();
        require(sensor>early_now,"test must inject arrival after early clock sample");
        // The previous publication ordering rejected this legitimate arrival.
        require(!unitree::common::commandCanPublish(early_now,sensor,b.last_command_time_ns,
            b.command_source_time_ns,b.lowstate_timeout_ns,b.command_timeout_ns),"old race not reproduced");
        std::lock_guard<std::mutex> lock(b.cmd_mutex);
        b.GuardLatestCommand();
        require(!b.command_fault.load()&&b.last_watchdog.count==0,"fresh DDS arrival caused false watchdog stop");
    }
    static void report(HardwareBridge& b) {b.ReportWatchdog();}
    static bool active(const HardwareBridge& b) {return b.state_machine.state==unitree::common::STATES::CTRL;}
    static void source(HardwareBridge& b,int64_t stamp) {b.robot_interface.sensor_time_ns=stamp;}
    static void nominalEnabled(HardwareBridge& b,bool enabled) {b.nominal_on_deadline=enabled;}
    static void reportedSourceAge(HardwareBridge& b,int64_t now) {
        std::lock_guard<std::mutex> lock(b.cmd_mutex);
        b.last_lowstate_time_ns.store(now-2'321'800);
        b.command_source_time_ns=now-31'229'900;
        b.last_command_time_ns=now-3'300'300;
        b.GuardLatestCommand();
        require(!b.command_fault.load(),"reported 31 ms source age rejected by relaxed profile");
    }
};
int64_t now() {return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();}
// Validate both the fail-safe motor fields and the raw-storage SDK CRC after
// replacement. A logically correct damping command with stale CRC is unusable.
void damping(Packet p) {
    for(int i=0;i<12;++i) require(p.motor_cmd()[i].kp()==0&&p.motor_cmd()[i].tau()==0&&p.motor_cmd()[i].kd()==3,"watchdog did not damp");
    require(p.crc()==unitree::common::crc32_core(reinterpret_cast<uint32_t*>(&p),(sizeof(p)>>2)-1),"CRC mismatch");
}
int main(int argc,char** argv) try {
    require(argc==2,"usage: hardpact_bridge_test CONFIG");
    // initializeDryRun loads the real controller but creates no DDS entities.
    // The mocked publisher below runs exactly the production GuardCommand.
    HardwareBridge bridge(argv[1],"/tmp/hardpact-dry.csv",false);bridge.initializeDryRun();
    unitree_go::msg::dds_::LowState_ sample{};
    sample.imu_state().quaternion()[0]=1;sample.imu_state().accelerometer()[2]=9.81;
    for(int i=0;i<12;++i) sample.motor_state()[i].q()=bridge.controller().stand_pos[i];
    auto packet=bridge.dryRunStep(sample,{0,0,0},true);
    HardwareBridgeTestAccess::arrivalRace(bridge,sample,now());
    HardwareBridgeTestAccess::reportedSourceAge(bridge,now());
    const auto config=YAML::LoadFile(argv[1]);
    const int64_t deadline=config["command_deadline_ms"].as<int64_t>()*1'000'000;
    const int64_t command_age=config["command_timeout_ms"].as<int64_t>()*1'000'000;
    const int64_t sensor_age=config["lowstate_timeout_ms"].as<int64_t>()*1'000'000;
    auto before=bridge.deadlineMisses();
    // The reported 6.45 ms update is below the new 10 ms soft deadline.
    HardwareBridgeTestAccess::late(bridge,now()-6'450'000);
    require(bridge.deadlineMisses()==before&&HardwareBridgeTestAccess::active(bridge),"slight overrun stopped control");
    // A completed update past the soft deadline must discard the QP correction
    // while preserving the exact actor target/gains and continuing CTRL.
    HardwareBridgeTestAccess::late(bridge,now()-deadline-1'000'000);
    auto nominal=bridge.dryRunWatchdog(now());
    require(bridge.nominalDeadlineFallbacks()==1&&HardwareBridgeTestAccess::active(bridge),"late update did not remain in nominal CTRL");
    const auto& robot=bridge.dryRunRobot();
    for(int j=0;j<12;++j) {
        const auto& m=nominal.motor_cmd()[j];const auto& old=packet.motor_cmd()[j];
        require(m.q()==old.q()&&m.kp()==old.kp()&&m.kd()==old.kd(),"nominal fallback changed target/gains");
        double total=m.kp()*(m.q()-robot.jpos[j])+m.kd()*(m.dq()-robot.jvel[j])+m.tau();
        double expected=std::clamp(robot.requested_total_torque[j],-bridge.controller().jtau_lim[j],bridge.controller().jtau_lim[j]);
        require(std::abs(total-expected)<2e-5,"nominal total torque reconstruction");
    }
    require(nominal.crc()==unitree::common::crc32_core(reinterpret_cast<uint32_t*>(&nominal),(sizeof(nominal)>>2)-1),"nominal fallback CRC mismatch");
    bridge.dryRunStep(sample,{0,0,0});
    require(HardwareBridgeTestAccess::active(bridge),"next update failed to resume QP control");
    // Neither a very old completion nor stale source data gets a new lease.
    HardwareBridgeTestAccess::late(bridge,now()-command_age-1'000'000);damping(bridge.dryRunWatchdog(now()));
    bridge.dryRunStep(sample,{0,0,0},true);
    HardwareBridgeTestAccess::source(bridge,now()-sensor_age-1'000'000);
    HardwareBridgeTestAccess::late(bridge,now()-deadline-1'000'000);
    require(!HardwareBridgeTestAccess::active(bridge)&&bridge.nominalDeadlineFallbacks()==1,"stale source revived nominal control");
    bridge.dryRunStep(sample,{0,0,0},true);
    HardwareBridgeTestAccess::nominalEnabled(bridge,false);
    HardwareBridgeTestAccess::late(bridge,now()-deadline-1'000'000);
    require(!HardwareBridgeTestAccess::active(bridge),"strict damping option ignored");
    HardwareBridgeTestAccess::nominalEnabled(bridge,true);
    bridge.dryRunStep(sample,{0,0,0},true);
    // Command-age expiry still overrides nominal fallback, even with a sensor
    // age younger than its independently configured limit.
    auto timestamp=now();
    damping(bridge.dryRunWatchdog(timestamp+command_age+1'000'000));
    // Even a completed result cannot overwrite watchdog damping.
    HardwareBridgeTestAccess::late(bridge,now());damping(bridge.dryRunWatchdog(now()));
    // Separate completed-late detection from the command-age watchdog. The
    // previous fault remains latched; the late update must also increment the
    // deadline counter and retain a CRC-valid damping packet.
    before=bridge.deadlineMisses();
    HardwareBridgeTestAccess::late(bridge,now()-deadline-1'000'000);
    require(bridge.deadlineMisses()==before+1,"late result not counted");
    damping(bridge.dryRunWatchdog(now()));
    HardwareBridgeTestAccess::report(bridge);
    require(bridge.nominalDeadlineFallbacks()==1,"latched watchdog fault revived nominal control");
    // A YAML-disabled diagnostic KF must still permit HardPACT startup and
    // produce the same first control packet, using the neural velocity alone.
    struct TemporaryConfig {
        std::filesystem::path path=std::filesystem::temp_directory_path()/
            ("hardpact-no-kf-"+std::to_string(now())+".yaml");
        ~TemporaryConfig() {std::error_code error;std::filesystem::remove(path,error);}
    } temporary;
    auto cfg=YAML::Clone(config);cfg["use_kalman_filter"]=false;
    cfg["hardpact_bundle"]=(std::filesystem::absolute(argv[1]).parent_path()/
        config["hardpact_bundle"].as<std::string>()).lexically_normal().string();
    {std::ofstream file(temporary.path);file<<cfg;require(bool(file),"write KF-disabled configuration");}
    HardwareBridge no_kf(temporary.path.string(),"/tmp/hardpact-no-kf.csv",false);
    no_kf.initializeDryRun();auto without=no_kf.dryRunStep(sample,{0,0,0},true);
    require(HardwareBridgeTestAccess::active(no_kf),"KF-disabled HardPACT did not enter CTRL");
    for(int j=0;j<12;++j) {
        const auto& a=packet.motor_cmd()[j];const auto& b=without.motor_cmd()[j];
        require(a.q()==b.q()&&a.kp()==b.kp()&&a.kd()==b.kd()&&std::abs(a.tau()-b.tau())<2e-5,
            "disabling diagnostic KF changed issued packet");
    }
    std::cout<<"PASS nominal deadline fallback/reconstruction/resume, soft deadline, stale/late damping, strict option, arrival race and CRC; no DDS initialized\n";return 0;
} catch(const std::exception& e) {std::cerr<<"FAIL "<<e.what()<<'\n';return 1;}
