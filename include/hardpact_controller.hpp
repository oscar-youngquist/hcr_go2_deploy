#pragma once
#include "basic_controller.hpp"
#include "hardpact/core.hpp"
#include <memory>
namespace unitree::common {
// The bridge calls GetInput() then Calculate() once per 5 ms substep, on one
// control thread. Calculate owns its internal four-substep policy cadence;
// the bridge must not decimate it to the policy's 20 ms period. Exceptions are
// handled by the bridge's stop/damping path, not converted to valid QP results.
class HardPACTController : public BasicUserController {
public:
    explicit HardPACTController(const std::string& config);
    ~HardPACTController() override;
    void loadParam() override;
    void loadPolicy() override;
    void prepareControlThread() override;
    void reset(BasicRobotInterface&, Gamepad&) override;
    void GetInput(BasicRobotInterface&, Gamepad&) override;
    void DummyCalculate() override;
    void Calculate() override;
    // Replace only this completed update's QP correction with bounded nominal
    // torque. The bridge checks age/deadline eligibility before calling this.
    bool useNominalFallback();
    std::vector<float> GetLog() override;
    // Last completed controller update; the QP result describes the projected
    // candidate BEFORE execution caps. requested_total is nominal PD+FF before
    // actuator saturation; selected_total is the command after correction caps.
    // Neither quantity is the motor's measured tau_est. Timings are wall-clock
    // microseconds of these code regions, not hard real-time guarantees.
    struct Diagnostics {
        hardpact::Result result;
        hardpact::V12 requested_total, selected_total;
        // Held 50 Hz model velocity [m/s], BODY axes, actually used by dynamics
        // and QP tracking. This is distinct from the bridge's logged KF estimate.
        Eigen::Vector3d neural_velocity_body=Eigen::Vector3d::Zero();
        // Decoder audit snapshots, held at 50 Hz (not extra CSV columns).
        // nominal is only populated by the v3 export. All torque values are
        // Nm; GRF is FR/FL/RR/RL x XYZ, yaw-local N, before contact masking.
        hardpact::V12 decoder_previous_total=hardpact::V12::Zero();
        hardpact::V12 decoder_nominal_total=hardpact::V12::Zero();
        hardpact::V12 predicted_grf_yaw=hardpact::V12::Zero();
        double inference_us=0,dynamics_us=0,assembly_us=0,total_us=0;
        uint64_t policy_updates=0,substeps=0;
        bool deadline_nominal=false;
    };
    // Synchronous control/test-thread access only; this reference is not a
    // synchronized snapshot for concurrent readers such as a DDS callback.
    const Diagnostics& diagnostics() const;
    // Test/baseline switch: invalidate solver seeds while retaining policy
    // history and cadence so QP-on/off comparisons use the same neural path.
    void setQPEnabled(bool enabled);
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
}
