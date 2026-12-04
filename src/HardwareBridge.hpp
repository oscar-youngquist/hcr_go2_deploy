#pragma once

#include <atomic>
#include <cstdint>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "unitree/common/thread/thread.hpp"
#include "unitree/idl/go2/LowCmd_.hpp"
#include "unitree/idl/go2/LowState_.hpp"
#include "unitree/robot/b2/motion_switcher/motion_switcher_client.hpp"
#include "unitree/robot/channel/channel_publisher.hpp"
#include "unitree/robot/channel/channel_subscriber.hpp"

#include "basic_controller.hpp"
#include "gamepad.hpp"
#include "linear_kf_observer.hpp"
#include "robot_interface.hpp"
#include "state_machine.hpp"

class HardwareBridge
{
public:
    HardwareBridge(const std::string &config_file_path,
                   const std::filesystem::path &log_file_path,
                   bool deactivate_motion_service);

    // Synchronous mock transport: never initializes DDS or releases robot mode.
    void initializeDryRun();
    unitree_go::msg::dds_::LowCmd_ dryRunWatchdog(int64_t now);
    // Tests can exercise the real commit/deadline branch without adding a
    // production sleep or a fault-injection option to the controller.
    friend struct HardwareBridgeTestAccess;
    unitree_go::msg::dds_::LowCmd_ dryRunStep(const unitree_go::msg::dds_::LowState_& sample,
        const std::array<float,3>& command, bool enter_control = false,
        int64_t sensor_timestamp = 0, const std::array<float,12>* completed_total = nullptr);
    // These reference accessors are for synchronous dry-run inspection only;
    // they are not safe concurrent views of an actively running controller.
    const unitree::common::BasicRobotInterface& dryRunRobot() const { return robot_interface; }
    uint64_t deadlineMisses() const { return deadline_misses.load(); }
    uint64_t nominalDeadlineFallbacks() const { return nominal_deadline_fallbacks.load(); }
    const unitree::common::BasicUserController& controller() const { return *ctrl; }
    ~HardwareBridge();

    void run();

private:
    struct RobotLogEntry;
    void InitDdsModel();
    void ReleaseMotionMode();
    void StartControl();
    void StartControlThread();
    void StartSendCmd();
    void LowStateMessageHandler(const void *message);
    void LowCmdWriteHandler();
    void GuardLatestCommand();
    void GuardCommand(int64_t now,int64_t sensor_time);
    void ReportWatchdog();
    void LoggingLoop();
    void PrintStatus();
    void RobotControl();
    void IntegrateGamepad();
    void UpdateStateMachine();
    void InitLowCmd();
    void SetCmd();
    void ProcessSnapshot(const unitree_go::msg::dds_::LowState_&, int64_t timestamp);
    void CommitControl(int64_t started);
    void ReportDeadline();
    void SitCallback();
    void StandCallback();
    void CtrlCallback();
    void Sitting();
    void Standing();
    void Damping(float kd = 3.0f);
    void UserControlStep(bool send_cmd = false);
    bool IsLowStateFresh() const;
    void ApplyDampingCommand(float kd = 3.0f);
    void HandleLoggingButtons();
    void StartLogging();
    void StopLogging();
    void LogCurrentRobotInterface();
    void WriteLogHeader();
    void WriteBufferedLogEntries(const std::vector<RobotLogEntry> &entries);

    unitree::robot::ChannelPublisherPtr<unitree_go::msg::dds_::LowCmd_> lowcmd_publisher;
    unitree::robot::ChannelSubscriberPtr<unitree_go::msg::dds_::LowState_> lowstate_subscriber;
    unitree::common::ThreadPtr low_cmd_write_thread, control_thread, status_thread, logging_thread;
    // LowCmd CRC is calculated over the object's raw storage, including
    // padding. Value-initialize it so those bytes are deterministic, matching
    // the Unitree SDK2 low-level examples and the robot's CRC calculation.
    unitree_go::msg::dds_::LowCmd_ cmd{};
    unitree_go::msg::dds_::LowState_ state{};

    unitree::common::Gamepad gamepad;
    unitree::common::REMOTE_DATA_RX remote{};
    unitree::common::PACTStateMachine state_machine;
    unitree::common::BasicUserController *ctrl = nullptr;
    unitree::common::BasicRobotInterface robot_interface;
    std::unique_ptr<unitree::common::LinearKFObserver> torso_estimator;
    std::unique_ptr<unitree::robot::b2::MotionSwitcherClient> motion_switcher_client;

    // state_mutex protects the received DDS packet and its paired timestamp;
    // cmd_mutex protects the complete outgoing packet, CRC and command times.
    // The control thread alone mutates robot_interface, estimator and state
    // machine. log_mutex protects copied records, never solver working state.
    std::mutex state_mutex, cmd_mutex, log_mutex;
    std::ofstream log_file;
    std::filesystem::path log_file_path;
    std::string config_file_path;
    bool deactivate_motion_service;

    struct RobotLogEntry
    {
        uint64_t iteration = 0;
        double time_seconds = 0.0;
        unitree::common::STATES state = unitree::common::STATES::DAMPING;
        unitree::common::BasicRobotInterface robot;
        std::array<double,10> hardpact_diagnostics{};
        bool deadline_nominal=false;
    };
    std::atomic<bool> logging_enabled{false};
    std::vector<RobotLogEntry> log_buffer;
    size_t log_flush_count = 500;
    uint64_t log_loop_period_us = 50'000;
    uint64_t control_iteration = 0;
    std::chrono::steady_clock::time_point log_time_zero;

    // Sensor timestamp is host arrival time, not the robot tick. It is atomic
    // so the publisher can check liveness without acquiring state_mutex; the
    // control thread copies it under state_mutex alongside its actual sample.
    std::atomic<int64_t> last_lowstate_time_ns{0};
    bool hardpact_mode = false;
    bool nominal_on_deadline = false;
    // Protected by cmd_mutex. Publisher damping must not renew these times:
    // otherwise its repeated writes could make a stalled computation look new.
    int64_t last_command_time_ns = 0, command_source_time_ns = 0;
    int64_t command_timeout_ns = 100'000'000, command_deadline_ns = 0;
    // Publisher sets this latch without touching control-thread state. The
    // control loop consumes it and stops; a late result cannot clear it merely
    // by reaching CommitControl after the watchdog has already fired.
    std::atomic<bool> command_fault{false};
    // cmd_mutex protects this persistent record. Current freshness may recover
    // before the next status print, but the reason for a latched stop must not.
    struct WatchdogRecord {
        uint64_t count=0;
        unsigned reasons=0; // bit 0 latest sensor, bit 1 source, bit 2 command
        double sensor_ms=0,source_ms=0,command_ms=0;
    };
    WatchdogRecord last_watchdog;
    uint64_t reported_watchdog_count=0;
    std::atomic<uint64_t> deadline_misses{0};
    std::atomic<uint64_t> nominal_deadline_fallbacks{0};
    // Rare fault snapshot, written by control and read by the status thread.
    // Keep console I/O out of the 200 Hz path. count and phase timings belong
    // to one completed-late update; phases are zero outside CTRL.
    struct DeadlineRecord {
        uint64_t count=0;
        unsigned int state=0;
        bool nominal=false;
        double elapsed_us=0,inference_us=0,dynamics_us=0,assembly_us=0,primary_us=0,recovery_us=0;
    };
    std::mutex deadline_mutex;
    DeadlineRecord last_deadline;
    uint64_t reported_deadline_count=0;
    int64_t lowstate_timeout_ns = 100'000'000;
    std::atomic<bool> watchdog_active{false};

    std::atomic<uint64_t> lowstate_count{0};
    std::atomic<uint64_t> lowcmd_attempt_count{0};
    std::atomic<uint64_t> lowcmd_success_count{0};
    std::atomic<float> motor0_position{0.0f};
    std::atomic<float> desired_motor0_position{0.0f};
    std::atomic<float> desired_motor0_kp{0.0f};
    std::atomic<unsigned int> motor0_mode{0};
    std::atomic<unsigned int> reported_state{0};
    std::atomic<unsigned int> reported_buttons{0};
    uint64_t previous_lowstate_count = 0;
    uint64_t previous_lowcmd_attempt_count = 0;
    uint64_t previous_lowcmd_success_count = 0;
};
