#include "HardwareBridge.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <iomanip>
#include <future>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <thread>

#include "conversion.hpp"
#include "pact_controller.hpp"
#include "command_watchdog.hpp"
#ifdef HARDPACT_ENABLED
#include "hardpact_controller.hpp"
#endif

using namespace unitree::common;
using namespace unitree::robot;

namespace
{
constexpr const char *kLowCmdTopic = "rt/lowcmd";
constexpr const char *kLowStateTopic = "rt/lowstate";

int64_t SteadyTimeNs()
{
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch()).count();
}

template <size_t N>
void AppendArrayHeaders(std::ostream &stream, const std::string &name)
{
    for (size_t i = 0; i < N; ++i) stream << ',' << name << '_' << i;
}

template <size_t N>
void AppendArrayValues(std::ostream &stream, const std::array<float, N> &values)
{
    for (float value : values) stream << ',' << value;
}

const char *StateName(unsigned int state)
{
    switch (static_cast<STATES>(state))
    {
    case STATES::DAMPING: return "DAMPING";
    case STATES::SIT: return "SIT";
    case STATES::STAND: return "STAND";
    case STATES::CTRL: return "CTRL";
    }
    return "UNKNOWN";
}
}

HardwareBridge::HardwareBridge(const std::string &config_file_path,
                               const std::filesystem::path &log_file_path,
                               bool deactivate_service)
    :
      log_file_path(log_file_path),
      config_file_path(config_file_path),
      deactivate_motion_service(deactivate_service)
{
    const auto cfg = YAML::LoadFile(config_file_path);
    // Select the controller explicitly; read only common transport settings
    // here so HardPACT never inherits PACT's policy-specific parameter loader.
    hardpact_mode = cfg["controller"] && cfg["controller"].as<std::string>() == "hardpact";
#ifdef HARDPACT_ENABLED
    if (hardpact_mode) ctrl = new HardPACTController(config_file_path);
#else
    if (hardpact_mode) throw std::runtime_error("Build with -DHARDPACT=ON");
#endif
    if (!ctrl) ctrl = new PACTController(config_file_path);
    auto limits = cfg["command_limit_max_abs"] ? cfg["command_limit_max_abs"].as<std::vector<float>>() : std::vector<float>{1,.5,1};
    if (limits.size()!=3 || std::any_of(limits.begin(), limits.end(), [](float x){return !std::isfinite(x)||x<0;}))
        throw std::runtime_error("command_limit_max_abs must contain three finite nonnegative limits");
    gamepad.setCommandLimits({limits[0],limits[1],limits[2]});
    auto milliseconds = [&](const char* name,int fallback) {
        int value=cfg[name]?cfg[name].as<int>():fallback;
        if(value<=0) throw std::runtime_error(std::string("Invalid interval: ")+name);
        return int64_t(value)*1'000'000;
    };
    lowstate_timeout_ns=milliseconds("lowstate_timeout_ms",100);
    command_timeout_ns=milliseconds("command_timeout_ms",100);
    // The configured completion deadline discards a late QP correction;
    // optional nominal fallback is bounded by command/source freshness below.
    // Preserve the legacy controller's timing unless HardPACT is chosen.
    command_deadline_ns=hardpact_mode?milliseconds("command_deadline_ms",5):0;
    nominal_on_deadline=hardpact_mode&&cfg["hardpact_nominal_on_deadline"]&&cfg["hardpact_nominal_on_deadline"].as<bool>();
    log_flush_count=cfg["log_flush_count"]?cfg["log_flush_count"].as<size_t>():500;
    double log_dt=cfg["log_loop_dt"]?cfg["log_loop_dt"].as<double>():.05;
    if(!log_flush_count||!std::isfinite(log_dt)||log_dt<=0) throw std::runtime_error("Invalid logging interval/count");
    log_loop_period_us=static_cast<uint64_t>(log_dt*1e6);
    log_buffer.reserve(log_flush_count);
    // HardPACT opts into audited body/world rotations, joint signs and
    // timestamp-based integration. Legacy PACT keeps its estimator conventions.
    if (!cfg["use_kalman_filter"] || cfg["use_kalman_filter"].as<bool>())
        torso_estimator=std::make_unique<LinearKFObserver>(config_file_path,cfg["dt"].as<float>(),hardpact_mode);
    // HardPACT uses neural velocity for control; the KF is an optional,
    // independent diagnostic. Its absence must not change controller inputs.
}

HardwareBridge::~HardwareBridge()
{
    // RecurrentThread::Wait requests termination and waits for its callback;
    // resetting the SDK shared_ptr alone does not join before freeing captures.
    // This also covers a worker-preparation exception, when run() unwinds before
    // publication begins. Keep ctrl and all mutexes alive until callbacks stop.
    for(auto* worker:{&low_cmd_write_thread,&control_thread,&status_thread,&logging_thread}) {
        if(*worker) {(*worker)->Wait();worker->reset();}
    }
    lowstate_subscriber.reset();
    delete ctrl;
}

void HardwareBridge::run()
{
    // Load, verify and prime the module before DDS publication. Thread-local
    // runtime setup still must run on the recurrent owner in StartControlThread.
    ctrl->loadParam();
    ctrl->loadPolicy();
    if(hardpact_mode) state_machine.SetPeriod(ctrl->dt);
    InitDdsModel();
    logging_thread = CreateRecurrentThreadEx(
        "logging", UT_CPU_ID_NONE, log_loop_period_us, &HardwareBridge::LoggingLoop, this);

    if (deactivate_motion_service)
    {
        ReleaseMotionMode();
    }

    StartControl();
}

void HardwareBridge::ReleaseMotionMode()
{
    // SDK client construction itself depends on DDS. Delay it until the real
    // hardware path, after DDS initialization; mock transport never enters here.
    motion_switcher_client=std::make_unique<unitree::robot::b2::MotionSwitcherClient>();
    motion_switcher_client->SetTimeout(10.0f);
    motion_switcher_client->Init();

    constexpr int kMaximumReleaseAttempts = 10;
    for (int attempt = 0; attempt <= kMaximumReleaseAttempts; ++attempt)
    {
        std::string robot_form;
        std::string motion_name;
        const int32_t check_result =
            motion_switcher_client->CheckMode(robot_form, motion_name);
        if (check_result != 0)
        {
            throw std::runtime_error(
                "MotionSwitcher CheckMode failed with error " +
                std::to_string(check_result) +
                "; refusing to start low-level command output");
        }

        if (motion_name.empty())
        {
            std::cout << "Low-level control handoff complete: no high-level motion mode is active."
                      << std::endl;
            return;
        }

        if (attempt == kMaximumReleaseAttempts)
        {
            throw std::runtime_error(
                "High-level motion mode '" + motion_name +
                "' remained active after " + std::to_string(kMaximumReleaseAttempts) +
                " release attempts; refusing to publish motor commands");
        }

        std::cout << "Releasing high-level motion mode: form='" << robot_form
                  << "' mode='" << motion_name << "' (attempt " << (attempt + 1)
                  << '/' << kMaximumReleaseAttempts << ")" << std::endl;
        const int32_t release_result = motion_switcher_client->ReleaseMode();
        if (release_result != 0)
        {
            throw std::runtime_error(
                "MotionSwitcher ReleaseMode failed with error " +
                std::to_string(release_result) +
                "; refusing to publish motor commands");
        }
        std::this_thread::sleep_for(std::chrono::seconds(2));
    }
}

void HardwareBridge::InitDdsModel()
{
    lowcmd_publisher.reset(new ChannelPublisher<unitree_go::msg::dds_::LowCmd_>(kLowCmdTopic));
    lowstate_subscriber.reset(new ChannelSubscriber<unitree_go::msg::dds_::LowState_>(kLowStateTopic));
    lowcmd_publisher->InitChannel();
    lowstate_subscriber->InitChannel(
        std::bind(&HardwareBridge::LowStateMessageHandler, this, std::placeholders::_1), 1);
}

void HardwareBridge::StartControl()
{
    InitLowCmd();
    std::cout << "Press START button to start!" << std::endl;
    while (true)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        IntegrateGamepad();
        if (gamepad.start.on_press) break;
    }

    std::cout << "Start!" << std::endl;
    Damping();
    StartControlThread();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    StartSendCmd();
    std::cout << "Start Send Cmd!" << std::endl;
    
    status_thread = CreateRecurrentThreadEx(
        "status", UT_CPU_ID_NONE, 1'000'000, &HardwareBridge::PrintStatus, this);

    while (true) std::this_thread::sleep_for(std::chrono::milliseconds(100));
}

void HardwareBridge::StartControlThread()
{
    // The promise is an explicit publication barrier. A fixed sleep is not a
    // bound on JIT/BLAS initialization, and warming a temporary thread would
    // leave the real worker uninitialized. The callback retains this same OS
    // thread for preparation and all later state/estimator/controller updates.
    auto ready=std::make_shared<std::promise<void>>();
    auto prepared=ready->get_future();
    const auto period=static_cast<uint64_t>(ctrl->dt*1'000'000.0f);
    control_thread=CreateRecurrentThreadEx("ctrl",UT_CPU_ID_NONE,period,
        [this,ready,initialized=false,failed=false]() mutable {
            if(failed) return;
            if(!initialized) {
                try {ctrl->prepareControlThread();initialized=true;ready->set_value();}
                catch(...) {failed=true;ready->set_exception(std::current_exception());return;}
            }
            RobotControl();
        });
    // Propagate a preparation failure before StartSendCmd can publish anything.
    prepared.get();
}

// Callback ownership ends at a coherent packet/timestamp copy. Estimation and
// robot_interface updates occur on the control thread, outside this DDS callback.
void HardwareBridge::LowStateMessageHandler(const void *message)
{
    std::lock_guard<std::mutex> lock(state_mutex);
    state = *static_cast<const unitree_go::msg::dds_::LowState_ *>(message);
    last_lowstate_time_ns.store(SteadyTimeNs(), std::memory_order_release);
    motor0_position.store(state.motor_state()[0].q(), std::memory_order_relaxed);
    motor0_mode.store(state.motor_state()[0].mode(), std::memory_order_relaxed);
    lowstate_count.fetch_add(1, std::memory_order_relaxed);
}

void HardwareBridge::IntegrateGamepad()
{
    std::lock_guard<std::mutex> lock(state_mutex);
    std::memcpy(remote.buff, state.wireless_remote().data(), sizeof(remote.buff));
    gamepad.update(remote.RF_RX);
}

void HardwareBridge::LowCmdWriteHandler()
{
    std::lock_guard<std::mutex> lock(cmd_mutex);
    // Runs even if inference or a QP stalls. Check and replace the packet
    // under the same lock as publication, including recomputing damping CRC.
    GuardLatestCommand();
    const bool succeeded = lowcmd_publisher->Write(cmd);
    lowcmd_attempt_count.fetch_add(1, std::memory_order_relaxed);
    if (succeeded) lowcmd_success_count.fetch_add(1, std::memory_order_relaxed);
}

void HardwareBridge::PrintStatus()
{
    const uint64_t states = lowstate_count.load(std::memory_order_relaxed);
    const uint64_t attempts = lowcmd_attempt_count.load(std::memory_order_relaxed);
    const uint64_t successes = lowcmd_success_count.load(std::memory_order_relaxed);
    const uint64_t state_rate = states - previous_lowstate_count;
    const uint64_t attempt_rate = attempts - previous_lowcmd_attempt_count;
    const uint64_t success_rate = successes - previous_lowcmd_success_count;
    previous_lowstate_count = states;
    previous_lowcmd_attempt_count = attempts;
    previous_lowcmd_success_count = successes;

    const unsigned int buttons = reported_buttons.exchange(0, std::memory_order_relaxed);
    std::ostringstream button_text;
    if (buttons & (1U << 0)) button_text << " L1";
    if (buttons & (1U << 1)) button_text << " R1";
    if (buttons & (1U << 2)) button_text << " R2";
    if (buttons & (1U << 3)) button_text << " A";
    if (buttons & (1U << 4)) button_text << " B";
    if (button_text.str().empty()) button_text << " none";

    std::cout << "[status] state="
              << StateName(reported_state.load(std::memory_order_relaxed))
              << " lowstate_rx=" << state_rate << "/s"
              << " lowcmd_tx_ok=" << success_rate << '/' << attempt_rate << "/s"
              << " tx_fail_total=" << (attempts - successes)
              << " motor0_mode=" << motor0_mode.load(std::memory_order_relaxed)
              << " motor0_q=" << std::fixed << std::setprecision(4)
              << motor0_position.load(std::memory_order_relaxed)
              << " motor0_q_des="
              << desired_motor0_position.load(std::memory_order_relaxed)
              << " motor0_kp=" << desired_motor0_kp.load(std::memory_order_relaxed)
              << " watchdog=" << (watchdog_active.load(std::memory_order_relaxed) ? "ACTIVE" : "ok")
              << " deadline_misses=" << deadline_misses.load()
              << " nominal_fallbacks=" << nominal_deadline_fallbacks.load()
              << " button_events:" << button_text.str()
              << std::endl;
    ReportDeadline();
    ReportWatchdog();
}

void HardwareBridge::ReportWatchdog()
{
    WatchdogRecord fault;
    {std::lock_guard<std::mutex> lock(cmd_mutex);fault=last_watchdog;}
    if(fault.count==reported_watchdog_count) return;
    reported_watchdog_count=fault.count;
    std::cout<<"[watchdog] count="<<fault.count<<" failed_checks="
        <<((fault.reasons&1)?"sensor ":"")<<((fault.reasons&2)?"source ":"")
        <<((fault.reasons&4)?"command ":"")
        <<"sensor_age_ms="<<fault.sensor_ms<<" source_age_ms="<<fault.source_ms
        <<" command_age_ms="<<fault.command_ms<<" action=DAMPING"<<std::endl;
}

void HardwareBridge::ReportDeadline()
{
    DeadlineRecord fault;
    {std::lock_guard<std::mutex> lock(deadline_mutex);fault=last_deadline;}
    if(fault.count==reported_deadline_count) return;
    reported_deadline_count=fault.count;
    // This status-thread diagnostic also works when CSV logging is disabled.
    // elapsed includes state processing and time waiting for the command lock;
    // the nested phase values describe only this update's controller work.
    std::cout<<"[deadline] count="<<fault.count<<" from="<<StateName(fault.state)
        <<" elapsed_us="<<fault.elapsed_us<<" budget_us="<<command_deadline_ns/1000
        <<" inference_us="<<fault.inference_us<<" dynamics_us="<<fault.dynamics_us
        <<" assembly_us="<<fault.assembly_us<<" primary_us="<<fault.primary_us
        <<" recovery_us="<<fault.recovery_us<<" action="<<(fault.nominal?"NOMINAL":"DAMPING")<<std::endl;
}

void HardwareBridge::StartSendCmd()
{
    low_cmd_write_thread = CreateRecurrentThreadEx(
        "writebasiccmd", UT_CPU_ID_NONE, 2000, &HardwareBridge::LowCmdWriteHandler, this);
}

void HardwareBridge::InitLowCmd()
{
    cmd.head()[0] = 0xFE;
    cmd.head()[1] = 0xEF;
    cmd.level_flag() = 0xFF;
    cmd.gpio() = 0;
    for (auto &motor : cmd.motor_cmd())
    {
        motor.mode() = 0x01;
        motor.q() = PosStopF;
        motor.kp() = 0.0f;
        motor.dq() = VelStopF;
        motor.kd() = 0.0f;
        motor.tau() = 0.0f;
    }
}

// Caller holds cmd_mutex. Publish all motor fields, source/production times and
// CRC as one generation; the publisher must never see a partially updated frame.
void HardwareBridge::SetCmd()
{
    last_command_time_ns=SteadyTimeNs();
    command_source_time_ns=robot_interface.sensor_time_ns;
    for (size_t i = 0; i < 12; ++i)
    {
        auto &motor = cmd.motor_cmd()[i];
        motor.q() = robot_interface.jpos_des[i];
        motor.dq() = robot_interface.jvel_des[i];
        motor.kp() = robot_interface.kp[i];
        motor.kd() = robot_interface.kd[i];
        motor.tau() = robot_interface.tau_ff[i];
    }
    desired_motor0_position.store(cmd.motor_cmd()[0].q(), std::memory_order_relaxed);
    desired_motor0_kp.store(cmd.motor_cmd()[0].kp(), std::memory_order_relaxed);
    cmd.crc() = crc32_core(reinterpret_cast<uint32_t *>(&cmd),
                           (sizeof(unitree_go::msg::dds_::LowCmd_) >> 2) - 1);
}

void HardwareBridge::UpdateStateMachine()
{
    if (gamepad.R1.on_press && gamepad.L1.pressed && state_machine.Sit()) SitCallback();
    if (gamepad.R2.on_press && gamepad.L1.pressed && state_machine.Stand()) StandCallback();
    if (gamepad.A.on_press && gamepad.L1.pressed && state_machine.Ctrl()) CtrlCallback();
    if (gamepad.B.on_press && gamepad.L1.pressed) state_machine.Stop();
}

void HardwareBridge::RobotControl()
{
    const auto started=SteadyTimeNs();
    unitree_go::msg::dds_::LowState_ snapshot;
    int64_t timestamp;
    {
        std::lock_guard<std::mutex> lock(state_mutex);
        snapshot=state;
        timestamp=last_lowstate_time_ns.load(std::memory_order_acquire);
    }
    // The estimator, controller and gamepad consume this same captured packet.
    // Release state_mutex before expensive computation so arrivals can continue.
    ProcessSnapshot(snapshot,timestamp);
    if(command_fault.exchange(false)) state_machine.Stop();
    if (!IsLowStateFresh() || robot_interface.sensor_time_ns==0)
    {
        watchdog_active.store(true, std::memory_order_relaxed);
        state_machine.Stop();
        Damping();
        {
            std::lock_guard<std::mutex> lock(cmd_mutex);
            SetCmd();
        }
        LogCurrentRobotInterface();
        ++control_iteration;
        return;
    }
    watchdog_active.store(false, std::memory_order_relaxed);
    std::memcpy(remote.buff,snapshot.wireless_remote().data(),sizeof(remote.buff));
    gamepad.update(remote.RF_RX);
    HandleLoggingButtons();
    UpdateStateMachine();
    reported_state.store(static_cast<unsigned int>(state_machine.state),
                         std::memory_order_relaxed);
    unsigned int buttons = 0;
    if (gamepad.L1.on_press) buttons |= 1U << 0;
    if (gamepad.R1.on_press) buttons |= 1U << 1;
    if (gamepad.R2.on_press) buttons |= 1U << 2;
    if (gamepad.A.on_press) buttons |= 1U << 3;
    if (gamepad.B.on_press) buttons |= 1U << 4;
    if (buttons != 0) reported_buttons.fetch_or(buttons, std::memory_order_relaxed);
    try { ctrl->GetInput(robot_interface, gamepad); }
    catch(const std::exception& e) {
        std::cerr << "Invalid controller input: " << e.what() << std::endl;
        state_machine.Stop(); command_fault.store(true);
    }

    switch (state_machine.state)
    {
    case STATES::SIT: Sitting(); break;
    case STATES::STAND: Standing(); break;
    case STATES::DAMPING: Damping(); break;
    case STATES::CTRL:
        try { UserControlStep(true); }
        catch(const std::exception& e) {
            std::cerr << "Controller stopped: " << e.what() << std::endl;
            state_machine.Stop(); Damping(); command_fault.store(true);
        }
        break;
    }

    CommitControl(started);
    LogCurrentRobotInterface();
    ++control_iteration;
}

void HardwareBridge::SitCallback()
{
    std::lock_guard<std::mutex> lock(state_mutex);
    ctrl->save_jpos(robot_interface);
    robot_interface.jpos_des = ctrl->start_pos;
    robot_interface.jvel_des.fill(0.0f);
    robot_interface.kp.fill(ctrl->stand_kp);
    robot_interface.kd.fill(ctrl->stand_kd);
    robot_interface.tau_ff.fill(0.0f);
}

void HardwareBridge::StandCallback()
{
    std::lock_guard<std::mutex> lock(state_mutex);
    ctrl->save_jpos(robot_interface);
    robot_interface.jpos_des = ctrl->start_pos;
    robot_interface.jvel_des.fill(0.0f);
    robot_interface.kp.fill(ctrl->stand_kp);
    robot_interface.kd.fill(ctrl->stand_kd);
    robot_interface.tau_ff.fill(0.0f);
}

void HardwareBridge::CtrlCallback()
{
    ctrl->reset(robot_interface, gamepad);
    robot_interface.jpos_des = ctrl->stand_pos;
    robot_interface.jvel_des.fill(0.0f);
    robot_interface.kp.fill(ctrl->ctrl_kp);
    robot_interface.kd.fill(ctrl->ctrl_kd);
    robot_interface.tau_ff.fill(0.0f);
}

void HardwareBridge::Damping(float kd)
{
    robot_interface.jpos_des.fill(0.0f);
    robot_interface.jvel_des.fill(0.0f);
    robot_interface.kp.fill(0.0f);
    robot_interface.kd.fill(kd);
    robot_interface.tau_ff.fill(0.0f);
    // If a result was discarded, log the damping command actually selected,
    // not the torque from that rejected controller update. tau_est stays separate.
    if(hardpact_mode) for(int i=0;i<12;++i) {
        const float requested=std::isfinite(robot_interface.jvel[i])?-kd*robot_interface.jvel[i]:0;
        robot_interface.requested_total_torque[i]=requested;
        robot_interface.selected_total_torque[i]=std::clamp(requested,-ctrl->jtau_lim[i],ctrl->jtau_lim[i]);
    }
}

void HardwareBridge::Sitting()
{
    state_machine.Sitting(*ctrl);
    robot_interface.jpos_des = ctrl->jpos_des;
}

void HardwareBridge::Standing()
{
    // HardPACT was primed before the loop; avoid extra JIT calls in standing
    // while retaining the pre-existing PACT standing behavior.
    if (!hardpact_mode) ctrl->DummyCalculate();
    state_machine.Standing(*ctrl);
    robot_interface.jpos_des = ctrl->jpos_des;
}

void HardwareBridge::UserControlStep(bool send_cmd)
{
    ctrl->Calculate();
#ifdef HARDPACT_ENABLED
    if(hardpact_mode) {
        const auto& diag=static_cast<HardPACTController*>(ctrl)->diagnostics();
        for(int i=0;i<12;++i) {
            robot_interface.requested_total_torque[i]=diag.requested_total[i];
            robot_interface.selected_total_torque[i]=diag.selected_total[i];
        }
    }
#endif
    if (send_cmd)
    {
        robot_interface.jpos_des = ctrl->jpos_des;
        robot_interface.jvel_des = ctrl->jvel_des;
        robot_interface.tau_ff = ctrl->jtau_des;
    }
}

bool HardwareBridge::IsLowStateFresh() const
{
    const int64_t last = last_lowstate_time_ns.load(std::memory_order_acquire);
    return last != 0 && SteadyTimeNs() - last <= lowstate_timeout_ns;
}

// Publisher-side fail-safe, with cmd_mutex held. It changes only the wire packet
// and diagnostic atomics, not estimator/controller/state-machine data. Deliberately
// leave command timestamps untouched so repeatedly publishing damping cannot
// rejuvenate the command generation which caused the watchdog trip.
void HardwareBridge::ApplyDampingCommand(float kd)
{
    for (size_t i = 0; i < 12; ++i)
    {
        auto &motor = cmd.motor_cmd()[i];
        motor.q() = 0.0f;
        motor.dq() = 0.0f;
        motor.kp() = 0.0f;
        motor.kd() = kd;
        motor.tau() = 0.0f;
    }
    desired_motor0_position.store(0.0f, std::memory_order_relaxed);
    desired_motor0_kp.store(0.0f, std::memory_order_relaxed);
    cmd.crc() = crc32_core(reinterpret_cast<uint32_t *>(&cmd),
                           (sizeof(unitree_go::msg::dds_::LowCmd_) >> 2) - 1);
}

void HardwareBridge::HandleLoggingButtons()
{
    if (gamepad.left.on_press) StartLogging();
    if (gamepad.right.on_press) StopLogging();
}

void HardwareBridge::StartLogging()
{
    if (logging_enabled.load(std::memory_order_relaxed)) return;
    std::lock_guard<std::mutex> lock(log_mutex);
    log_buffer.clear();
    if (log_file.is_open()) log_file.close();
    std::filesystem::create_directories(log_file_path.parent_path());
    log_file.open(log_file_path);
    if (!log_file)
    {
        std::cerr << "Failed to open log file: " << log_file_path << std::endl;
        return;
    }
    WriteLogHeader();
    log_time_zero = std::chrono::steady_clock::now();
    logging_enabled.store(true, std::memory_order_release);
    std::cout << "Started logging: " << log_file_path << std::endl;
}

void HardwareBridge::StopLogging()
{
    if (!logging_enabled.exchange(false, std::memory_order_acq_rel)) return;
    std::lock_guard<std::mutex> lock(log_mutex);
    WriteBufferedLogEntries(log_buffer);
    log_buffer.clear();
    log_file.flush();
    log_file.close();
    std::cout << "Stopped logging: " << log_file_path << std::endl;
}

void HardwareBridge::LogCurrentRobotInterface()
{
    if (!logging_enabled.load(std::memory_order_acquire)) return;
    RobotLogEntry entry;
    entry.iteration = control_iteration;
    entry.time_seconds = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - log_time_zero).count();
    entry.state = state_machine.state;
#ifdef HARDPACT_ENABLED
    if(hardpact_mode) {
        const auto& d=static_cast<HardPACTController*>(ctrl)->diagnostics();
        // Candidate residual/objective/gap refer to the last QP solve, before
        // execution clipping. Read alongside state and selected torque: during
        // damping these are not certificates for the packet now being issued.
        entry.hardpact_diagnostics={double(d.result.stage),d.result.residual,d.result.objective,d.result.gap,
            d.inference_us,d.dynamics_us,d.assembly_us,d.result.primary_us,d.result.recovery_us,d.total_us};
        entry.deadline_nominal=state_machine.state==STATES::CTRL&&d.deadline_nominal;
    }
#endif
    {
        std::lock_guard<std::mutex> lock(state_mutex);
        entry.robot = robot_interface;
    }
    std::lock_guard<std::mutex> lock(log_mutex);
    if (logging_enabled.load(std::memory_order_relaxed)) log_buffer.push_back(entry);
}

void HardwareBridge::LoggingLoop()
{
    std::lock_guard<std::mutex> lock(log_mutex);
    if (!log_file.is_open() || log_buffer.size() < log_flush_count) return;
    std::vector<RobotLogEntry> entries;
    entries.swap(log_buffer);
    WriteBufferedLogEntries(entries);
    log_file.flush();
}

void HardwareBridge::WriteLogHeader()
{
    log_file << "iteration,time_seconds,state";
    AppendArrayHeaders<12>(log_file, "jpos");
    AppendArrayHeaders<12>(log_file, "jvel");
    AppendArrayHeaders<12>(log_file, "tau");
    AppendArrayHeaders<4>(log_file, "quat");
    AppendArrayHeaders<3>(log_file, "rpy");
    AppendArrayHeaders<3>(log_file, "gyro");
    AppendArrayHeaders<3>(log_file, "projected_gravity");
    AppendArrayHeaders<3>(log_file, "acc");
    AppendArrayHeaders<3>(log_file, "torso_pos_est");
    AppendArrayHeaders<3>(log_file, "torso_vel_world_est");
    AppendArrayHeaders<3>(log_file, "torso_vel_body_est");
    AppendArrayHeaders<3>(log_file, "cmd");
    AppendArrayHeaders<12>(log_file, "jpos_des");
    AppendArrayHeaders<12>(log_file, "jvel_des");
    AppendArrayHeaders<12>(log_file, "kp");
    AppendArrayHeaders<12>(log_file, "kd");
    AppendArrayHeaders<12>(log_file, "tau_ff");
    if(hardpact_mode) {
        AppendArrayHeaders<12>(log_file,"requested_total_torque");
        AppendArrayHeaders<12>(log_file,"selected_total_torque");
        AppendArrayHeaders<12>(log_file,"completed_total_torque");
        log_file<<",sensor_time_ns,completed_torque_time_ns,qp_stage,normalized_residual,objective,gap,inference_us,dynamics_us,assembly_us,primary_us,recovery_us,controller_us,deadline_nominal";
    }
    log_file << '\n';
}

void HardwareBridge::WriteBufferedLogEntries(const std::vector<RobotLogEntry> &entries)
{
    if (!log_file.is_open()) return;
    for (const auto &entry : entries)
    {
        const auto &robot = entry.robot;
        log_file << entry.iteration << ',' << entry.time_seconds << ',' << static_cast<int>(entry.state);
        AppendArrayValues(log_file, robot.jpos); AppendArrayValues(log_file, robot.jvel);
        AppendArrayValues(log_file, robot.tau); AppendArrayValues(log_file, robot.quat);
        AppendArrayValues(log_file, robot.rpy); AppendArrayValues(log_file, robot.gyro);
        AppendArrayValues(log_file, robot.projected_gravity); AppendArrayValues(log_file, robot.acc);
        AppendArrayValues(log_file, robot.torso_pos_est); AppendArrayValues(log_file, robot.torso_vel_world_est);
        AppendArrayValues(log_file, robot.torso_vel_body_est); AppendArrayValues(log_file, robot.cmd);
        AppendArrayValues(log_file, robot.jpos_des); AppendArrayValues(log_file, robot.jvel_des);
        AppendArrayValues(log_file, robot.kp); AppendArrayValues(log_file, robot.kd);
        AppendArrayValues(log_file, robot.tau_ff);
        if(hardpact_mode) {
            AppendArrayValues(log_file,robot.requested_total_torque);
            AppendArrayValues(log_file,robot.selected_total_torque);
            AppendArrayValues(log_file,robot.completed_total_torque);
            log_file<<','<<robot.sensor_time_ns<<','<<robot.completed_torque_time_ns;
            for(double v:entry.hardpact_diagnostics) log_file<<','<<v;
            log_file<<','<<entry.deadline_nominal;
        }
        log_file << '\n';
    }
}

// Control-thread only. A malformed packet gets timestamp zero and cannot enter
// the persistent KF. SetState takes a mutable message, so use a private copy.
void HardwareBridge::ProcessSnapshot(const unitree_go::msg::dds_::LowState_& snapshot,int64_t timestamp)
{
    auto copy=snapshot;
    robot_interface.SetState(copy);
    robot_interface.sensor_time_ns=timestamp;
    auto finite=[](const auto& values) {return std::all_of(values.begin(),values.end(),[](float x){return std::isfinite(x);});};
    float norm=0;for(float x:robot_interface.quat) norm+=x*x;
    if(!finite(robot_interface.jpos)||!finite(robot_interface.jvel)||!finite(robot_interface.quat)||
       !finite(robot_interface.gyro)||!finite(robot_interface.acc)||norm<1e-6f) {
        robot_interface.sensor_time_ns=0;
        return; // Never poison the persistent estimator with an invalid sample.
    }
    if(torso_estimator) {
        torso_estimator->Update(snapshot,timestamp);
        robot_interface.SetTorsoEstimate(torso_estimator->GetEstimatedPosition(),
            torso_estimator->GetEstimatedVelocityWorld(),torso_estimator->GetEstimatedVelocityBody());
    }
    // Snapshot the preceding issued packet. Reconstruct PD+FF at fresh joint
    // state, then actuator saturation. This is a hardware approximation to the
    // previous completed physics substep, kept distinct from motor tau_est.
    // This may be a watchdog damping packet, not the controller's last desired
    // packet. Reconstruct what the publisher currently owns at the new q/qd.
    std::lock_guard<std::mutex> lock(cmd_mutex);
    for(int i=0;i<12;++i) {
        const auto& motor=cmd.motor_cmd()[i];
        const float total=motor.kp()*(motor.q()-robot_interface.jpos[i])+
            motor.kd()*(motor.dq()-robot_interface.jvel[i])+motor.tau();
        robot_interface.completed_total_torque[i]=std::clamp(total,-ctrl->jtau_lim[i],ctrl->jtau_lim[i]);
    }
    robot_interface.completed_torque_time_ns=timestamp;
}
// The budget starts before snapshot processing, so it includes estimation and
// inference as well as the QP. This check cannot preempt a blocked solver; the
// independent publisher's age watchdog handles that case while computation runs.
void HardwareBridge::CommitControl(int64_t started)
{
    std::lock_guard<std::mutex> lock(cmd_mutex);
    // Waiting behind publication also consumes this update's budget.
    const auto sensor=last_lowstate_time_ns.load(std::memory_order_acquire);
    const auto now=SteadyTimeNs();
    const bool late=command_deadline_ns>0&&now-started>command_deadline_ns;
    const bool faulted=command_fault.load();
    bool nominal=false;
#ifdef HARDPACT_ENABLED
    // Only a completed update can supply a nominal action. Do not revive a
    // publisher watchdog fault or renew an arbitrarily old computation. Source
    // age is checked independently from arrivals of newer sensor packets.
    if(late&&!faulted&&nominal_on_deadline&&state_machine.state==STATES::CTRL&&
       now-started<=command_timeout_ns&&freshTimestamp(now,sensor,lowstate_timeout_ns)&&
       freshTimestamp(now,robot_interface.sensor_time_ns,lowstate_timeout_ns)) {
        auto* hard=static_cast<HardPACTController*>(ctrl);
        nominal=hard->useNominalFallback();
        if(nominal) {
            robot_interface.tau_ff=ctrl->jtau_des;
            for(int i=0;i<12;++i) robot_interface.selected_total_torque[i]=hard->diagnostics().selected_total[i];
            ++nominal_deadline_fallbacks;
        }
    }
#endif
    if(late || faulted) {
        if(late) {
            DeadlineRecord fault;fault.count=++deadline_misses;
            fault.nominal=nominal;
            fault.state=static_cast<unsigned int>(state_machine.state);fault.elapsed_us=(now-started)/1000.;
#ifdef HARDPACT_ENABLED
            if(hardpact_mode&&state_machine.state==STATES::CTRL) {
                const auto& d=static_cast<HardPACTController*>(ctrl)->diagnostics();
                fault.inference_us=d.inference_us;fault.dynamics_us=d.dynamics_us;fault.assembly_us=d.assembly_us;
                fault.primary_us=d.result.primary_us;fault.recovery_us=d.result.recovery_us;
            }
#endif
            {std::lock_guard<std::mutex> lock(deadline_mutex);last_deadline=fault;}
        }
        if(!nominal) {state_machine.Stop(); Damping();}
        // A late solve cannot overwrite the publisher's watchdog damping.
    }
    // Commit nominal or damping for a late update, never its late QP result.
    SetCmd();
}
// Exercise the same parameter, priming and state-machine code with no DDS
// initialization, publisher, recurrent thread or motion-service interaction.
void HardwareBridge::initializeDryRun()
{
    ctrl->loadParam();ctrl->loadPolicy();if(hardpact_mode) state_machine.SetPeriod(ctrl->dt);InitLowCmd();Damping();
}
unitree_go::msg::dds_::LowCmd_ HardwareBridge::dryRunStep(
    const unitree_go::msg::dds_::LowState_& sample,const std::array<float,3>& command,bool enter_control,
    int64_t sensor_timestamp,const std::array<float,12>* completed_total)
{
    const auto started=SteadyTimeNs();
    last_lowstate_time_ns.store(started);
    ProcessSnapshot(sample,sensor_timestamp>0?sensor_timestamp:started);
    // A simulation may inject its own integration clock into ProcessSnapshot.
    // Freshness/command leases must still use host arrival time, as live DDS
    // does; otherwise a faster-than-real-time rollout looks like future data
    // and incorrectly rejects an otherwise eligible nominal deadline fallback.
    if(robot_interface.sensor_time_ns!=0) robot_interface.sensor_time_ns=started;
    // Only the mock/simulator supplies completed actuator torque explicitly.
    // The real hardware path uses the approximation in ProcessSnapshot. Sensor
    // integration/completed-substep timestamps may follow simulated time here;
    // command freshness and completion budgets use host steady-clock time.
    if(completed_total) robot_interface.completed_total_torque=*completed_total;
    gamepad.ly=command[0];gamepad.lx=-command[1];gamepad.rx=-command[2];
    if(enter_control) {state_machine.Ctrl();CtrlCallback();}
    try {
        ctrl->GetInput(robot_interface,gamepad);
        if(state_machine.state==STATES::CTRL) UserControlStep(true);else Damping();
    } catch(...) {state_machine.Stop();Damping();throw;}
    CommitControl(started);
    return cmd;
}

// Caller holds cmd_mutex. Latch the fault so an in-flight solve cannot overwrite
// damping; the control thread, not this publisher callback, performs Stop().
void HardwareBridge::GuardLatestCommand()
{
    // Caller holds cmd_mutex, stabilizing production/source timestamps. DDS
    // may still update the sensor atomic. Read it BEFORE sampling the clock:
    // reading now first can classify a packet arriving between the two reads
    // as a future timestamp and spuriously latch damping. Later arrivals are
    // handled on the next publication; genuine future/stale stamps still fail.
    const auto sensor=last_lowstate_time_ns.load(std::memory_order_acquire);
    const auto now=SteadyTimeNs();
    GuardCommand(now,sensor);
}
void HardwareBridge::GuardCommand(int64_t now,int64_t sensor)
{
    unsigned reasons=0;
    if(!freshTimestamp(now,sensor,lowstate_timeout_ns)) reasons|=1;
    if(!freshTimestamp(now,command_source_time_ns,lowstate_timeout_ns)) reasons|=2;
    if(!freshTimestamp(now,last_command_time_ns,command_timeout_ns)) reasons|=4;
    if (reasons || command_fault.load())
    {
        if(!command_fault.exchange(true)&&reasons) {
            ++last_watchdog.count;last_watchdog.reasons=reasons;
            last_watchdog.sensor_ms=(now-sensor)/1e6;
            last_watchdog.source_ms=(now-command_source_time_ns)/1e6;
            last_watchdog.command_ms=(now-last_command_time_ns)/1e6;
        }
        ApplyDampingCommand();
        watchdog_active.store(true, std::memory_order_relaxed);
    }
}
// Same guard as live publication, with an injected monotonic timestamp to test
// stalled-command and stale-sensor behavior without sleeping or sending DDS.
unitree_go::msg::dds_::LowCmd_ HardwareBridge::dryRunWatchdog(int64_t now)
{
    std::lock_guard<std::mutex> lock(cmd_mutex);
    GuardCommand(now,last_lowstate_time_ns.load(std::memory_order_acquire));
    return cmd;
}
