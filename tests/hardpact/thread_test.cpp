#include "HardwareBridge.hpp"
#include "hardpact_controller.hpp"
#include "fixtures.hpp"
#include <cstring>
#include <thread>

using namespace unitree::common;
using namespace hardpact::test;

// Use the production recurrent-thread bootstrap and RobotControl callback,
// rather than warming/inferencing on the test's main thread. Only DDS arrival
// and publication are mocked. All controller/estimator state has one owner.
struct HardwareBridgeTestAccess {
    static void receive(HardwareBridge& b,const unitree_go::msg::dds_::LowState_& s) {b.LowStateMessageHandler(&s);}
    static void start(HardwareBridge& b) {b.StartControlThread();}
    static void stop(HardwareBridge& b) {b.control_thread->Wait();b.control_thread.reset();}
    static unsigned state(const HardwareBridge& b) {return b.reported_state.load();}
    static uint64_t iterations(const HardwareBridge& b) {return b.control_iteration;}
    static void report(HardwareBridge& b) {b.ReportDeadline();}
    static void publish(HardwareBridge& b) {
        std::lock_guard<std::mutex> lock(b.cmd_mutex);b.GuardLatestCommand();
    }
};

int main(int argc,char** argv) try {
    require(argc==2,"usage: hardpact_thread_test CONFIG");
    HardwareBridge bridge(argv[1],"/tmp/hardpact-thread.csv",false);
    bridge.initializeDryRun(); // Load/prime on main, exactly as live startup.
    unitree_go::msg::dds_::LowState_ sample{};
    sample.imu_state().quaternion()[0]=1;
    sample.imu_state().accelerometer()[2]=9.81;
    for(int i=0;i<12;++i) sample.motor_state()[i].q()=bridge.controller().stand_pos[i];
    for(int i=0;i<4;++i) sample.foot_force()[i]=35;
    HardwareBridgeTestAccess::receive(bridge,sample);
    HardwareBridgeTestAccess::start(bridge);
    // This thread feeds a stationary mock robot at 500 Hz while the actual SDK
    // worker runs at 200 Hz. Exercise stand -> CTRL -> STOP -> stand -> CTRL.
    // Do not call any Torch thread-query API here on the worker: even querying
    // get_num_threads() lazily initializes ATen and would mask the original bug.
    auto epoch=std::chrono::steady_clock::now();
    uint64_t ctrl_samples=0,unexpected_damping=0;
    bool stop_seen=false,stand_seen=false;
    for(int tick=0;tick<4000;++tick) {
        const double t=tick*.002;
        REMOTE_DATA_RX remote{};
        if((t>=.2&&t<.24)||(t>=4.6&&t<4.64)) {remote.RF_RX.btn.components.L1=1;remote.RF_RX.btn.components.R2=1;}
        if((t>=1.4&&t<1.44)||(t>=5.8&&t<5.84)) {remote.RF_RX.btn.components.L1=1;remote.RF_RX.btn.components.A=1;}
        if(t>=4.2&&t<4.24) {remote.RF_RX.btn.components.L1=1;remote.RF_RX.btn.components.B=1;}
        std::memcpy(sample.wireless_remote().data(),remote.buff,sizeof(remote.buff));
        HardwareBridgeTestAccess::receive(bridge,sample);
        // Exercise the same publisher watchdog without sending a DDS packet.
        HardwareBridgeTestAccess::publish(bridge);
        const auto state=HardwareBridgeTestAccess::state(bridge);
        if((t>1.5&&t<4.1)||(t>5.9&&t<7.9)) {
            if(state==static_cast<unsigned>(STATES::CTRL)) ++ctrl_samples;
            else ++unexpected_damping;
        }
        if(t>.4&&t<1.3&&state==static_cast<unsigned>(STATES::STAND)) stand_seen=true;
        if(t>4.3&&t<4.5&&state==static_cast<unsigned>(STATES::DAMPING)) stop_seen=true;
        std::this_thread::sleep_until(epoch+std::chrono::microseconds((tick+1)*2000));
    }
    // Join before reading control-owned counters/diagnostics or destroying it.
    HardwareBridgeTestAccess::stop(bridge);
    HardwareBridgeTestAccess::report(bridge);
    const auto& diag=dynamic_cast<const HardPACTController&>(bridge.controller()).diagnostics();
    std::cout<<"recurrent control: iterations="<<HardwareBridgeTestAccess::iterations(bridge)
        <<" ctrl_samples="<<ctrl_samples<<" unexpected_damping="<<unexpected_damping
        <<" deadline_misses="<<bridge.deadlineMisses()<<" nominal_fallbacks="<<bridge.nominalDeadlineFallbacks()<<" final_policy_updates="<<diag.policy_updates<<'\n';
    require(stand_seen&&stop_seen,"gamepad stand/STOP transitions missing");
    require(ctrl_samples>2000&&unexpected_damping==0,"control entry did not remain active");
    require(bridge.deadlineMisses()==bridge.nominalDeadlineFallbacks(),"unhandled recurrent control deadline miss");
    require(diag.policy_updates>=90,"second control entry did not run the policy");
    std::cout<<"PASS main-thread load, worker preparation, repeated CTRL entry and STOP; no DDS initialized\n";
    return 0;
} catch(const std::exception& e) {std::cerr<<"FAIL "<<e.what()<<'\n';return 1;}
