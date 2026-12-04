#pragma once
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <array>
#include <memory>
#include <string>

// Numerical boundary shared by the pinned Nov29 and liquid-finetuned handoffs.
// Neural inference is
// float32; all mechanics, QP assembly and solver arithmetic here use double.
// This layer has no DDS, simulator or Torch dependencies. Callers supply one
// coherent state and own the lifetime/thread confinement of each object.
namespace hardpact {
using Vec = Eigen::VectorXd;
// Row-major storage matches the exported binary fixtures and ProxQP dense
// matrix views. Converting an Eigen column-major buffer by raw pointer would
// silently transpose/reorder fixture matrices.
using Mat = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
using V12 = Eigen::Matrix<double,12,1>;
using V18 = Eigen::Matrix<double,18,1>;
using Q19 = Eigen::Matrix<double,19,1>;
// Two distinct horizons: constraints use one 5 ms physics/control substep;
// the neural policy and velocity tracking objective use 20 ms. Neither value
// is a measured solver duration, and the policy period is not a QP hold time.
inline constexpr double substep = .005;
inline constexpr double policy_period = .020;
// This canonical ordering is shared by policy actions, Unitree motor packets
// and fixture columns. The URDF traversal order must be explicitly permuted.
inline constexpr std::array<const char*,12> joints = {"FR_hip_joint","FR_thigh_joint","FR_calf_joint",
    "FL_hip_joint","FL_thigh_joint","FL_calf_joint","RR_hip_joint","RR_thigh_joint","RR_calf_joint",
    "RL_hip_joint","RL_thigh_joint","RL_calf_joint"};

// Fixed export parameters. Read from the checksummed handoff, never live training config.
struct Settings {
    // Position [rad], velocity [rad/s], absolute actuator torque [Nm], then
    // per-substep correction caps [Nm] (hip/thigh/calf = 12/12/18). caps bound
    // intervention around current
    // nominal torque, not torque slew relative to the previous substep.
    V12 qmin, qmax, vmax, limits, caps;
    double torque_weight, force_weight, contact_weight, attitude_weight, height_weight;
    double planar_weight, yaw_weight, torque_scale, force_scale, contact_scale, attitude_scale;
    double height_scale, planar_scale, yaw_scale, height_target, height_kp, height_kd;
    double attitude_kp, attitude_kd, horizon, beta, friction, threshold, regularization;
    // Recovery slack is joint acceleration [rad/s^2]. feasibility is a maximum
    // NORMALIZED inequality violation; it is not a tolerance in physical units.
    double slack_weight, slack_scale, feasibility;
    explicit Settings(const std::string& bundle);
};
// Reject modified exports including source/fixtures before loading the neural module.
void verifyBundle(const std::string& bundle);
// Full floating-base equation: M*a + h = S^T*tau + J^T*f + Jb^T*W.
// Generalized vectors are [body linear(3), body angular(3), joint(12)].
// a differentiates those body components; its first three entries alone are
// not classical world linear acceleration. h includes Coriolis and gravity.
struct Mechanics {
    Eigen::Matrix<double,18,18> M;
    V18 h;
    // Four stacked world-axis linear foot Jacobians at the foot origins.
    // Jb is linear-first, world-axis spatial motion at the base-link origin;
    // neither Jacobian uses the translated-to-world-origin WORLD convention.
    Eigen::Matrix<double,12,18> J;
    Eigen::Matrix<double,6,18> Jb;
    // Affine foot acceleration term exactly as computed by the archived BARD
    // adapter's spatial acceleration convention at zero generalized a.
    V12 foot_bias;
    V12 foot_position_body; // estimator frame/sign audit; not an extra QP input
};
class Dynamics {
public:
    explicit Dynamics(const std::string& urdf);
    ~Dynamics();
    // q: xyz, xyzw, canonical joints; v: BODY linear, BODY angular, canonical qd.
    void compute(const Q19& q, const V18& v, Mechanics& out);
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
// One solve's input. q/qd, orientation and body angular rate refresh at 200 Hz.
// Deployment force/contact/height and BODY linear velocity originate in held
// 50 Hz neural predictions; their world axes refresh with live pose. Numerical
// fixtures may supply independent velocities to check each assembly term.
// All fields used by assemble() must be populated by the caller before solving.
struct Input {
    Mechanics mechanics;
    // q/qd: canonical rad/rad/s. nominal: bounded TOTAL torque [Nm], including
    // physical PD. force: four WORLD XYZ predictions [N]. kp/kd: effective
    // physical gains [Nm/rad, Nm/(rad/s)] used on the actual command wire.
    V12 q, qd, nominal, force, kp, kd;
    // External load [Fx,Fy,Fz,Mx,My,Mz], WORLD axes, about the base origin.
    // The decoder moment already includes any force lever arm.
    Eigen::Matrix<double,6,1> wrench;
    Eigen::Vector4d contact;
    Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};
    // command = body vx, vy [m/s], body wz [rad/s]. Deployment velocity_body is
    // the HELD neural linear velocity for mechanics and planar tracking;
    // estimated_velocity_world is that velocity rotated by current attitude
    // for height damping. omega_body is fresh IMU angular velocity [rad/s].
    Eigen::Vector3d velocity_body, omega_body, command, estimated_velocity_world;
    // Learned terrain-relative torso height [m], not KF world z and not a
    // height error. The default initializer does not replace the live estimate.
    double height = .38;
};
// Allocate once at construction; primary/recovery own their buffers independently.
struct Problem {
    // Solver variable z is dimensionless: x_phys = diag(scale)*z, where
    // x_phys=[12 torques,12 forces,(12 recovery slacks)]. The pinned scales are
    // 40 Nm, 250 N and 100 rad/s^2 respectively, repeated over each block.
    // Minimize .5*z^T*Q*z + p^T*z, subject to G*z <= h; no equalities.
    // physical_G*x_phys <= physical_h is retained to rebuild recovery scaling.
    // acceleration_map acts on PHYSICAL x, not normalized z. Recovery appends
    // zero columns because slack relaxes an envelope without applying a force.
    Mat Q, G, physical_G, acceleration_map;
    Vec p, h, physical_h, scale, row_scale;
    V18 acceleration_offset;
    V12 lower_acceleration, upper_acceleration;
    // Assembly validity only, not a certificate for any solution. Primary is
    // invalid for an empty hard joint envelope even if recovery remains valid.
    bool valid = false;
    explicit Problem(bool recovery=false);
};
void assemble(const Settings&, const Input&, Problem& primary, Problem& recovery);
// A selected candidate before execution caps. A stage 0/1 certificate applies
// to this torque/force/slack tuple only. execute() may change torque and thereby
// invalidate its joint/endpoint certificate. Stage 2 has no such certificate.
struct Result {
    int stage = 2; // 0 primary, 1 softened joint envelope, 2 deterministic fallback
    V12 torque = V12::Zero(), force = V12::Zero(), slack = V12::Zero();
    V18 acceleration = V18::Zero();
    // Diagnostics describe the last solver candidate evaluated. For fallback
    // they can be defaults or a rejected candidate's metrics, not evidence that
    // fallback is feasible. Objective constants are omitted; gap is report-only.
    double residual = 0, objective = 0, gap = 0;
    double primary_us = 0, recovery_us = 0;
    int iterations = 0;
};
class Solver {
public:
    // backend: 0 automatic, 1 primal LDLT, 2 primal-dual LDLT.
    explicit Solver(int backend=2, bool warm=true);
    ~Solver();
    // Discard both stages' warm-start eligibility without reallocating buffers.
    // A Solver instance is single-control-thread state, not shared between robots.
    void reset();
    Result solve(const Settings&, const Input&, const Problem&, const Problem&);
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
// Deterministic actuator fallback: nonfinite coordinates become zero, then
// each joint is clamped to its absolute torque bound. No joint/contact proof.
V12 boundedNominal(const V12& requested, const V12& limits);
// Full-strength intervention around CURRENT bounded nominal torque, with
// per-joint caps; a rejected/fallback result bypasses correction blending.
V12 execute(const Settings&, const V12& nominal, const Result& selected);
// Unitree transport receives physical kp/kd and physical FF, so motor/branch
// scaling happens exactly once before this boundary. Unsupported zero FF gain
// is rejected explicitly; no hidden position allocation or division by zero.
V12 reconstructFF(const V12& selected, const V12& physical_pd, const V12& motor_ff);
}
