#pragma once

#include <array>
#include <chrono>
#include <cstdint>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace quadruped {

using Vec2 = Eigen::Vector2d;
using Vec3 = Eigen::Vector3d;
using Mat2 = Eigen::Matrix2d;
using Quat = Eigen::Quaterniond;

constexpr int kMaxMotors = 8;
constexpr int kMaxLegs = 4;
constexpr int kDofPerLeg = 2;

inline uint64_t nowNs() {
    return static_cast<uint64_t>(               
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch())
            .count());
}

enum class LegId : uint8_t { FL = 0, FR = 1, RL = 2, RR = 3 };

// 原始 IMU 采样，仿真和实机共用。
struct ImuSample {
    Quat quat{Quat::Identity()};     // w,x,y,z, FLU
    Vec3 rpy{0.0, 0.0, 0.0};        // roll/pitch/yaw, rad, FLU
    Vec3 omega_body{0.0, 0.0, 0.0}; // 机身角速度, rad/s
    Vec3 acc_body{0.0, 0.0, 0.0};   // 机身比力, m/s^2
    uint64_t stamp_us = 0;
    uint16_t status = 0;
    bool valid = false;
};

constexpr int legIndex(LegId id) { return static_cast<int>(id); }

// 转子侧指令；q/dq/tau 都是转子侧。
struct MotorCommand {
    float q = 0.0f;
    float dq = 0.0f;
    float tau = 0.0f;
    float kp = 0.0f;
    float kd = 0.0f;
};

// 转子侧反馈。
struct MotorFeedback {
    float q = 0.0f;
    float dq = 0.0f;
    float tau = 0.0f;
    int8_t temp = 0;
    uint8_t id = 0;
    uint8_t mode = 0;
    uint8_t error = 0;
    bool valid = false;
    uint64_t stamp_ns = 0;
};

// 关节侧状态。
struct JointState {
    Vec2 q{0.0, 0.0};
    Vec2 dq{0.0, 0.0};
    Vec2 tau{0.0, 0.0};
};

//单腿目标关节控制指令
struct JointCommand {
    Vec2 q_des{0.0, 0.0};
    Vec2 dq_des{0.0, 0.0};
    Vec2 tau_ff{0.0, 0.0};
};

//单腿完整实时状态
struct LegState {
    JointState joint;
    Vec2 foot{0.0, 0.0};
    Vec2 foot_vel{0.0, 0.0};
    Mat2 J{Mat2::Zero()};
    bool valid = false;
    bool jac_valid = false;
};

}  // namespace quadruped
