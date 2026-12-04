#pragma once

#include <array>
#include <iostream>
#include "common/mathTools.h"

#include "comm.h"
#include "unitree/idl/go2/LowState_.hpp"
#include "unitree/idl/go2/LowCmd_.hpp"
#include "conversion.hpp"

namespace unitree::common
{

    constexpr double PosStopF = (2.146E+9f);
    constexpr double VelStopF = (16000.0f);

    class BasicRobotInterface
    {
    public:
        BasicRobotInterface()
        {
            jpos_des.fill(0.);
            jvel_des.fill(0.);
            kp.fill(0.);
            kd.fill(0.);
            tau_ff.fill(0.);
            projected_gravity.fill(0.);
            projected_gravity.at(2) = -1.0;
            cmd.fill(0.);
            torso_pos_est.fill(0.);
            torso_vel_world_est.fill(0.);
            torso_vel_body_est.fill(0.);
        }

        void SetTorsoEstimate(const std::array<float, 3> &pos,
                              const std::array<float, 3> &vel_world,
                              const std::array<float, 3> &vel_body)
        {
            torso_pos_est = pos;
            torso_vel_world_est = vel_world;
            torso_vel_body_est = vel_body;
        }
        /**
         * @brief 将接收到的底层状态保存到robot_interface中
         * @param state 底层状态
         * @note 底层状态中包含了机器人当前的姿态、速度、力矩等信息
        */
        void SetState(unitree_go::msg::dds_::LowState_ &state)
        {
            // imu
            const unitree_go::msg::dds_::IMUState_ &imu = state.imu_state();
            quat = imu.quaternion();
            rpy = imu.rpy();
            gyro = imu.gyroscope();
            acc = imu.accelerometer();
            UpdateProjectedGravity();

            // motor
            const std::array<unitree_go::msg::dds_::MotorState_, 20> &motor = state.motor_state();
            for (size_t i = 0; i < 12; ++i)
            {
                const unitree_go::msg::dds_::MotorState_ &m = motor.at(i);
                jpos.at(i) = m.q();
                jvel.at(i) = m.dq();
                tau.at(i) = m.tau_est();
            }
        }

        // tau is measured/estimated motor torque; completed_total_torque is a
        // separate timestamped reconstructed execution input for HardPACT.
        // Host steady-clock nanoseconds (or injected mock clock), zero = invalid.
        // completed_torque_time is the sensor snapshot at which reconstruction
        // was evaluated, not a separately measured motor-torque sample time.
        int64_t sensor_time_ns = 0, completed_torque_time_ns = 0;
        // All torque arrays are Nm, ordered FR/FL/RR/RL x hip/thigh/calf.
        // requested = fresh PD + held neural FF, before actuator saturation;
        // selected = total after QP selection and per-joint correction caps;
        // completed = preceding packet's saturated PD+FF at fresh q/qd on
        // hardware, or the last completed physics-step actuator torque in tests.
        std::array<float, 12> completed_total_torque{}, requested_total_torque{}, selected_total_torque{};
        std::array<float, 12> jpos{}, jvel{}, tau{};
        // Unitree IMU quaternion is WXYZ, rotating body vectors into world.
        // The Pinocchio adapter explicitly converts storage to XYZW.
        std::array<float, 4> quat{1,0,0,0};
        std::array<float, 3> rpy, gyro, projected_gravity, acc, cmd;
        std::array<float, 3> torso_pos_est, torso_vel_world_est, torso_vel_body_est;
        std::array<float, 12> jpos_des, jvel_des, kp, kd, tau_ff;

    private:
        inline void UpdateProjectedGravity()
        {
            // inverse quat
            float w = quat.at(0);
            float x = -quat.at(1);
            float y = -quat.at(2);
            float z = -quat.at(3);

            float x2 = x * x;
            float y2 = y * y;
            float z2 = z * z;
            float w2 = w * w;
            float xy = x * y;
            float xz = x * z;
            float yz = y * z;
            float wx = w * x;
            float wy = w * y;
            float wz = w * z;

            projected_gravity.at(0) = -2 * (xz + wy);
            projected_gravity.at(1) = -2 * (yz - wx);
            projected_gravity.at(2) = -(w2 - x2 - y2 + z2);
        }
    };
} // namespace unitree::common
