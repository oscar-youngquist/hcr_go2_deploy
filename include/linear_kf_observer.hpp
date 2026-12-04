#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <string>

#include <eigen3/Eigen/Dense>
#include <yaml-cpp/yaml.h>

#include "unitree/idl/go2/LowState_.hpp"

namespace unitree::common
{
class LinearKFObserver
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    // canonical_frames opts HardPACT into the audited conventions while the
    // default preserves the original PACT path. All position/velocity states
    // are world aligned; incoming gyro and proper acceleration are body aligned.
    explicit LinearKFObserver(const std::string &config_file_path, float dt, bool canonical_frames=false) : dt_(dt), canonical_frames_(canonical_frames)
    {
        LoadParams(config_file_path);
        Setup();
    }

    void Update(const unitree_go::msg::dds_::LowState_ &state, int64_t timestamp=0)
    {
        // HardPACT uses arrival timestamps, once per coherent sensor snapshot.
        // Bound integration after a pause; bridge freshness/command watchdogs
        // handle the stale state. DACT retains its historical estimator path.
        if(canonical_frames_ && timestamp>0) {
            if(timestamp==previous_timestamp_) return;
            if(previous_timestamp_>0) {
                // Integration and process covariance must use the same elapsed
                // time. Clamping to 0.5--20 ms bounds numerical jumps; it does
                // not certify freshness (the bridge makes that decision).
                dt_=std::clamp(float(timestamp-previous_timestamp_)*1e-9f,.0005f,.02f);
                A_.block<3,3>(0,3)=dt_*Eigen::Matrix3f::Identity();
                B_.block<3,3>(3,0)=dt_*Eigen::Matrix3f::Identity();
                Q0_.block<3,3>(0,0)=dt_/20*Eigen::Matrix3f::Identity();
                Q0_.block<3,3>(3,3)=dt_*9.8f/20*Eigen::Matrix3f::Identity();
                Q0_.block<12,12>(6,6)=dt_*Eigen::Matrix<float,12,12>::Identity();
            }
            previous_timestamp_=timestamp;
        }
        Eigen::Matrix<float, 18, 18> Q = Eigen::Matrix<float, 18, 18>::Identity();
        Q.block<3, 3>(0, 0) = Q0_.block<3, 3>(0, 0) * process_noise_pimu_;
        Q.block<3, 3>(3, 3) = Q0_.block<3, 3>(3, 3) * process_noise_vimu_;
        Q.block<12, 12>(6, 6) = Q0_.block<12, 12>(6, 6) * process_noise_pfoot_;

        Eigen::Matrix<float, 28, 28> R = Eigen::Matrix<float, 28, 28>::Identity();
        R.block<12, 12>(0, 0) = R0_.block<12, 12>(0, 0) * sensor_noise_pimu_rel_foot_;
        R.block<12, 12>(12, 12) = R0_.block<12, 12>(12, 12) * sensor_noise_vimu_rel_foot_;
        R.block<4, 4>(24, 24) = R0_.block<4, 4>(24, 24) * sensor_noise_zfoot_;

        const auto &imu = state.imu_state();
        const Eigen::Vector3f acc(imu.accelerometer()[0], imu.accelerometer()[1], imu.accelerometer()[2]);
        const Eigen::Vector3f gyro(imu.gyroscope()[0], imu.gyroscope()[1], imu.gyroscope()[2]);
        Eigen::Quaternionf body_quat(imu.quaternion()[0], imu.quaternion()[1],
                                     imu.quaternion()[2], imu.quaternion()[3]);
        body_quat = body_quat.norm() <= 1e-6f ? Eigen::Quaternionf::Identity() : body_quat.normalized();
        Rbw_ = body_quat.toRotationMatrix();
        // Unitree quaternion is BODY -> WORLD. Legacy DACT used its inverse;
        // corrected path is enabled for HardPACT without changing DACT behavior.
        const Eigen::Matrix3f Rwb = canonical_frames_ ? Rbw_ : Eigen::Matrix3f(Rbw_.transpose());
        // Despite the legacy member name Rbw_, it stores body->world rotation.
        // A stationary tilted IMU measures R^T*[0,0,g]; rotate it, then subtract
        // world gravity once. Rotating in the opposite direction creates drift.
        const Eigen::Vector3f a_world = Rwb * acc + Eigen::Vector3f(0.0f, 0.0f, -9.81f);

        Eigen::Matrix<float, 4, 1> foot_heights = Eigen::Matrix<float, 4, 1>::Zero();
        const Eigen::Vector3f base_pos = xhat_.block<3, 1>(0, 0);
        const Eigen::Vector3f base_vel = xhat_.block<3, 1>(3, 0);
        for (int leg = 0; leg < 4; ++leg)
        {
            const int i1 = 3 * leg;
            const int q_index = 6 + i1;
            const Eigen::Vector3f joints(state.motor_state()[i1].q(),
                                         state.motor_state()[i1 + 1].q(),
                                         state.motor_state()[i1 + 2].q());
            // J below differentiates internally negated thigh/calf angles;
            // apply that same coordinate conversion to their rates once.
            const Eigen::Vector3f qd(state.motor_state()[i1].dq(),
                                     -state.motor_state()[i1 + 1].dq(),
                                     -state.motor_state()[i1 + 2].dq());
            Eigen::Vector3f p_rel = Eigen::Vector3f::Zero();
            Eigen::Matrix3f J = Eigen::Matrix3f::Zero();
            ComputeLegPositionAndJacobian(joints, leg, p_rel, J);
            const Eigen::Vector3f p_f = Rwb * p_rel;
            // Relative foot velocity includes base rotation omega x p and
            // the joint contribution, both in body axes before world rotation.
            const Eigen::Vector3f dp_f = Rwb * (gyro.cross(p_rel) + J * qd);
            // Measured foot force weights this hardware-available KF only.
            // It does not replace HardPACT's learned contact probabilities or
            // learned height used by QP assembly.
            const float trust = std::clamp(
                static_cast<float>(state.foot_force()[leg]) / sensor_airbag_contact_lower_, 0.0f, 1.0f);
            constexpr float high_suspect = 100.0f;

            Q.block<3, 3>(q_index, q_index) *= 1.0f + (1.0f - trust) * high_suspect;
            R.block<3, 3>(12 + i1, 12 + i1) *= 1.0f + (1.0f - trust) * high_suspect;
            R(24 + leg, 24 + leg) *= 1.0f + (1.0f - trust) * high_suspect;
            ps_.segment<3>(i1) = -p_f;
            vs_.segment<3>(i1) = (1.0f - trust) * base_vel + trust * (-dp_f);
            foot_heights(leg) = (1.0f - trust) * (base_pos.z() + p_f.z());
        }

        Eigen::Matrix<float, 28, 1> y;
        y << ps_, vs_, foot_heights;
        xhat_ = A_ * xhat_ + B_ * a_world;
        // Materialize these matrices: `auto` would retain lazy Eigen expressions
        // referencing P_, which is overwritten below. That would make the
        // covariance update depend on aliasing/evaluation order.
        const Eigen::Matrix<float,18,18> predicted_cov = A_ * P_ * A_.transpose() + Q;
        const Eigen::Matrix<float,28,28> innovation_cov = C_ * predicted_cov * C_.transpose() + R;
        const Eigen::Matrix<float,18,28> gain_rhs = predicted_cov * C_.transpose();
        xhat_ += gain_rhs * innovation_cov.ldlt().solve(y - C_ * xhat_);
        P_ = (Eigen::Matrix<float, 18, 18>::Identity() -
              gain_rhs * innovation_cov.ldlt().solve(C_)) * predicted_cov;
        P_ = (P_ + P_.transpose()) * 0.5f;
    }

    std::array<float, 3> GetEstimatedPosition() const { return ToArray(xhat_.block<3, 1>(0, 0)); }
    std::array<float, 3> GetEstimatedVelocityWorld() const { return ToArray(xhat_.block<3, 1>(3, 0)); }
    // In the audited path, invert body->world to expose the body-frame velocity
    // needed by Pinocchio's free-flyer tangent vector and the controller.
    std::array<float, 3> GetEstimatedVelocityBody() const { return ToArray((canonical_frames_ ? Eigen::Matrix3f(Rbw_.transpose()) : Rbw_) * xhat_.block<3, 1>(3, 0)); }

    // Public audit hook: Jacobian with respect to canonical Unitree joint
    // angles, rather than the internal negated thigh/calf coordinates.
    // Chain rule for tests/external callers: d p/d q_unitree = J_internal *
    // diag(1,-1,-1). Update() instead uses J_internal and converted rates.
    void LegKinematics(const Eigen::Vector3f& q,int leg,Eigen::Vector3f& p,Eigen::Matrix3f& J) const {
        ComputeLegPositionAndJacobian(q,leg,p,J);J.col(1)*=-1;J.col(2)*=-1;
    }
private:
    template <typename T>
    static void LoadOptional(const YAML::Node &cfg, const char *key, T &value)
    {
        if (cfg[key]) value = cfg[key].as<T>();
    }

    void LoadParams(const std::string &path)
    {
        const YAML::Node cfg = YAML::LoadFile(path);
        LoadOptional(cfg, "estimator_dt", dt_);
        LoadOptional(cfg, "imu_process_noise_position", process_noise_pimu_);
        LoadOptional(cfg, "imu_process_noise_velocity", process_noise_vimu_);
        LoadOptional(cfg, "foot_process_noise_position", process_noise_pfoot_);
        LoadOptional(cfg, "foot_sensor_noise_position", sensor_noise_pimu_rel_foot_);
        LoadOptional(cfg, "foot_sensor_noise_velocity", sensor_noise_vimu_rel_foot_);
        LoadOptional(cfg, "foot_height_sensor_noise", sensor_noise_zfoot_);
        LoadOptional(cfg, "foot_force_contact_threshold", sensor_airbag_contact_lower_);
        LoadOptional(cfg, "go2_body_length", body_length_);
        LoadOptional(cfg, "go2_body_width", body_width_);
        LoadOptional(cfg, "go2_abad_link_length", abad_link_length_);
        LoadOptional(cfg, "go2_hip_link_length", hip_link_length_);
        LoadOptional(cfg, "go2_knee_link_length", knee_link_length_);
    }

    void Setup()
    {
        A_.setIdentity();
        A_.block<3, 3>(0, 3) = dt_ * Eigen::Matrix3f::Identity();
        B_.setZero();
        B_.block<3, 3>(3, 0) = dt_ * Eigen::Matrix3f::Identity();
        C_.setZero();
        for (int leg = 0; leg < 4; ++leg)
        {
            C_.block<3, 3>(3 * leg, 0).setIdentity();
            C_.block<3, 3>(3 * leg, 6 + 3 * leg) = -Eigen::Matrix3f::Identity();
            C_.block<3, 3>(12 + 3 * leg, 3).setIdentity();
            C_(24 + leg, 8 + 3 * leg) = 1.0f;
        }
        P_.setIdentity();
        P_ *= 100.0f;
        Q0_.setIdentity();
        Q0_.block<3, 3>(0, 0) *= dt_ / 20.0f;
        Q0_.block<3, 3>(3, 3) *= dt_ * 9.8f / 20.0f;
        Q0_.block<12, 12>(6, 6) *= dt_;
        R0_.setIdentity();
    }

    void ComputeLegPositionAndJacobian(const Eigen::Vector3f &q, int leg,
                                       Eigen::Vector3f &p, Eigen::Matrix3f &J) const
    {
        const float side = (leg == 0 || leg == 2) ? -1.0f : 1.0f;
        const float s1 = std::sin(q[0]), c1 = std::cos(q[0]);
        // Thigh/calf angles are negated inside this geometric convention;
        // Update likewise negates their velocities. J differentiates those
        // internal angles, so signs are applied exactly once, not twice.
        const float s2 = std::sin(-q[1]), c2 = std::cos(-q[1]);
        const float s3 = std::sin(-q[2]), c3 = std::cos(-q[2]);
        const float c23 = c2 * c3 - s2 * s3, s23 = s2 * c3 + c2 * s3;
        p = {knee_link_length_ * s23 + hip_link_length_ * s2,
             abad_link_length_ * side * c1 + knee_link_length_ * s1 * c23 + hip_link_length_ * c2 * s1,
             abad_link_length_ * side * s1 - knee_link_length_ * c1 * c23 - hip_link_length_ * c1 * c2};
        p += GetHipLocation(leg);
        J << 0.0f, knee_link_length_ * c23 + hip_link_length_ * c2, knee_link_length_ * c23,
             knee_link_length_ * c1 * c23 + hip_link_length_ * c1 * c2 - abad_link_length_ * side * s1,
             -knee_link_length_ * s1 * s23 - hip_link_length_ * s1 * s2, -knee_link_length_ * s1 * s23,
             knee_link_length_ * s1 * c23 + hip_link_length_ * c2 * s1 + abad_link_length_ * side * c1,
             knee_link_length_ * c1 * s23 + hip_link_length_ * c1 * s2, knee_link_length_ * c1 * s23;
    }

    Eigen::Vector3f GetHipLocation(int leg) const
    {
        return {(leg < 2) ? 0.5f * body_length_ : -0.5f * body_length_,
                (leg == 1 || leg == 3) ? 0.5f * body_width_ : -0.5f * body_width_, 0.0f};
    }

    static std::array<float, 3> ToArray(const Eigen::Vector3f &v) { return {v[0], v[1], v[2]}; }

    // State: world base position (3), world base velocity (3), then four world
    // foot positions (12). No simulator root-truth signal enters this filter.
    Eigen::Matrix<float, 18, 1> xhat_ = Eigen::Matrix<float, 18, 1>::Zero();
    Eigen::Matrix<float, 12, 1> ps_ = Eigen::Matrix<float, 12, 1>::Zero(), vs_ = ps_;
    Eigen::Matrix<float, 18, 18> A_, Q0_, P_;
    Eigen::Matrix<float, 28, 28> R0_;
    Eigen::Matrix<float, 18, 3> B_;
    Eigen::Matrix<float, 28, 18> C_;
    Eigen::Matrix3f Rbw_ = Eigen::Matrix3f::Identity();
    float dt_ = 0.002f;
    bool canonical_frames_ = false;
    int64_t previous_timestamp_ = 0;
    float process_noise_pimu_ = 0.02f, process_noise_vimu_ = 0.02f, process_noise_pfoot_ = 0.002f;
    float sensor_noise_pimu_rel_foot_ = 0.001f, sensor_noise_vimu_rel_foot_ = 0.1f;
    float sensor_noise_zfoot_ = 0.001f, sensor_airbag_contact_lower_ = 15.0f;
    float body_length_ = 0.3868f, body_width_ = 0.093f;
    float abad_link_length_ = 0.0955f, hip_link_length_ = 0.213f, knee_link_length_ = 0.213f;
};
} // namespace unitree::common
