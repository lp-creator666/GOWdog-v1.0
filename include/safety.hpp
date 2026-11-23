#pragma once

#include <array>
#include <cstdint>

#include "config.hpp"
#include "types.hpp"

namespace quadruped {

// SafetyGuard 的故障码。SafetyReport::level 只区分 Ok/Fault；
// Clamped 预留给以后“限幅后仍可运行”的策略。
enum class SafetyCode : int {
    Ok = 0,
    NotCalibrated,      // zero_valid / limits_valid 未就绪
    FeedbackInvalid,    // valid=false 或 q/dq/tau 非有限
    FeedbackMode,       // 不在 FOC 模式
    FeedbackError,      // 电机 error 非零
    OverTemperature,    // 超过 temp_max
    StateInvalid,       // LegState.valid=false 或关节量非有限
    JointLimit,         // q/q_des 进入软限位 margin
    JointVelocity,      // dq/dq_des 超限
    JointTorque,        // 关节/转子力矩超限
    TrackingError,      // q_des 与 q 偏差过大
    CommandInvalid,     // JointCommand 非有限
    MotorCommandInvalid,// MotorCommand 非有限
    MotorGain,          // kp/kd 超过 SDK 上限
    Timeout             // 循环超过 loop_deadline_ms
};

// 最后一道门：输入本拍状态、原始反馈、关节指令和转子指令，只报告不修改。
// 调用顺序：Leg::toMotor -> SafetyGuard::check -> cmd_prev。
class SafetyGuard {
public:
    SafetyGuard(const LegConfig& leg,
                const std::array<MotorConfig, 2>& motors,
                const SafetyConfig& safety);

    SafetyReport check(const LegState& state,
                       const std::array<MotorFeedback, 2>& feedback,
                       const JointCommand& joint_cmd,
                       const std::array<MotorCommand, 2>& motor_cmd,
                       uint64_t now_ns);

    void reset();

private:
    LegConfig leg_;
    std::array<MotorConfig, 2> motors_;
    SafetyConfig cfg_;
    uint64_t last_ns_ = 0;
};

}  // namespace quadruped
