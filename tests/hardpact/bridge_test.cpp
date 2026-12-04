#include "HardwareBridge.hpp"
#include "fixtures.hpp"
#include "conversion.hpp"
using namespace hardpact::test;
using Packet=unitree_go::msg::dds_::LowCmd_;
// Call the production commit path with a synthetic start time. No test-only
// sleep, solver option or fault-injection branch is added to runtime control.
struct HardwareBridgeTestAccess {
    static void late(HardwareBridge& bridge,int64_t started) {bridge.CommitControl(started);}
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
    // 16 ms is older than the configured 15 ms command limit but younger than
    // the 30 ms sensor limit. A live sensor stream alone must not keep it valid.
    auto timestamp=now();
    damping(bridge.dryRunWatchdog(timestamp+16'000'000)); // sensors still fresh, command expired
    // Even a completed result cannot overwrite watchdog damping.
    HardwareBridgeTestAccess::late(bridge,now());damping(bridge.dryRunWatchdog(now()));
    // Separate completed-late detection from the command-age watchdog. The
    // previous fault remains latched; the 6 ms update must also increment the
    // deadline counter and retain a CRC-valid damping packet.
    auto before=bridge.deadlineMisses();
    HardwareBridgeTestAccess::late(bridge,now()-6'000'000);
    require(bridge.deadlineMisses()==before+1,"late result not counted");
    damping(bridge.dryRunWatchdog(now()));
    std::cout<<"PASS mocked publisher age, late-result discard, damping and CRC; no DDS initialized\n";return 0;
} catch(const std::exception& e) {std::cerr<<"FAIL "<<e.what()<<'\n';return 1;}
