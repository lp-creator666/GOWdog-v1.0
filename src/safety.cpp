#include "safety.hpp"

#include <cmath>

namespace quadruped {

SafetyGuard::SafetyGuard(const LegConfig& leg,
                         const std::array<MotorConfig, 2>& motors,
                         const SafetyConfig& safety)
    : leg_(leg), motors_(motors), cfg_(safety) {}

void SafetyGuard::reset() { last_ns_ = 0; }

SafetyReport SafetyGuard::check(const LegState& state,
                                const std::array<MotorFeedback, 2>& feedback,
                                const JointCommand& joint_cmd,
                                const std::array<MotorCommand, 2>& motor_cmd,
                                uint64_t now_ns) {
    const auto fault = [](SafetyCode code) {
        return SafetyReport{SafetyLevel::Fault, static_cast<int>(code)};
    };

    // 1. 标定门控：没有 zero/limits 就不允许进入控制。
    if (!leg_.limits_valid) return fault(SafetyCode::NotCalibrated);
    for (const MotorConfig& m : motors_) {
        if (!m.zero_valid) return fault(SafetyCode::NotCalibrated);
    }

    // 2. 循环超时。第一次调用只建立基线。
    const uint64_t deadline_ns =
        static_cast<uint64_t>(cfg_.loop_deadline_ms) * 1000000ULL;
    if (last_ns_ != 0 && now_ns >= last_ns_ &&
        now_ns - last_ns_ > deadline_ns) {
        last_ns_ = now_ns;
        return fault(SafetyCode::Timeout);
    }
    last_ns_ = now_ns;

    // 3. 原始反馈：总线层已查 CRC/ID/mode/有限值，这里再守一次。
    for (int i = 0; i < 2; ++i) {
        const MotorFeedback& f = feedback[i];
        if (!f.valid || !std::isfinite(f.q) || !std::isfinite(f.dq) ||
            !std::isfinite(f.tau)) {
            return fault(SafetyCode::FeedbackInvalid);
        }
        if (f.mode != 1) return fault(SafetyCode::FeedbackMode);
        if (f.error != 0) return fault(SafetyCode::FeedbackError);
        if (static_cast<double>(f.temp) > cfg_.temp_max) {
            return fault(SafetyCode::OverTemperature);
        }
    }

    // 4. 关节状态：限位、速度、力矩。
    if (!state.valid) return fault(SafetyCode::StateInvalid);
    if (!state.joint.q.allFinite() || !state.joint.dq.allFinite() ||
        !state.joint.tau.allFinite()) {
        return fault(SafetyCode::StateInvalid);
    }

    for (int i = 0; i < 2; ++i) {
        const double lo = leg_.q_min_rad[i] + cfg_.q_margin_rad;
        const double hi = leg_.q_max_rad[i] - cfg_.q_margin_rad;
        if (!(lo <= hi) || state.joint.q[i] < lo || state.joint.q[i] > hi) {
            return fault(SafetyCode::JointLimit);
        }
        if (std::abs(state.joint.dq[i]) > cfg_.dq_max_joint_rad_s) {
            return fault(SafetyCode::JointVelocity);
        }
        if (std::abs(state.joint.tau[i]) > cfg_.tau_total_max_joint ||
            std::abs(state.joint.tau[i]) >
                cfg_.tau_total_max_rotor * motors_[i].gear) {
            return fault(SafetyCode::JointTorque);
        }
    }

    // 5. 关节指令：目标也要在软限位内。
    if (!joint_cmd.q_des.allFinite() || !joint_cmd.dq_des.allFinite() ||
        !joint_cmd.tau_ff.allFinite()) {
        return fault(SafetyCode::CommandInvalid);
    }
    for (int i = 0; i < 2; ++i) {
        const double lo = leg_.q_min_rad[i] + cfg_.q_margin_rad;
        const double hi = leg_.q_max_rad[i] - cfg_.q_margin_rad;
        if (!(lo <= hi) || joint_cmd.q_des[i] < lo ||
            joint_cmd.q_des[i] > hi) {
            return fault(SafetyCode::JointLimit);
        }
        if (std::abs(joint_cmd.dq_des[i]) > cfg_.dq_max_joint_rad_s) {
            return fault(SafetyCode::JointVelocity);
        }
        if (std::abs(joint_cmd.tau_ff[i]) > cfg_.tau_total_max_joint ||
            std::abs(joint_cmd.tau_ff[i]) >
                cfg_.tau_total_max_rotor * motors_[i].gear) {
            return fault(SafetyCode::JointTorque);
        }
    }

    // 6. 最终转子指令：kp/kd、dq、tau 的最后一道检查。
    for (int i = 0; i < 2; ++i) {
        const MotorCommand& m = motor_cmd[i];
        if (!std::isfinite(m.q) || !std::isfinite(m.dq) ||
            !std::isfinite(m.tau) || !std::isfinite(m.kp) ||
            !std::isfinite(m.kd)) {
            return fault(SafetyCode::MotorCommandInvalid);
        }
        if (m.kp < 0.0f || m.kd < 0.0f ||
            static_cast<double>(m.kp) > cfg_.kp_sdk_max ||
            static_cast<double>(m.kd) > cfg_.kd_sdk_max) {
            return fault(SafetyCode::MotorGain);
        }
        if (std::abs(static_cast<double>(m.dq)) >
            cfg_.dq_max_joint_rad_s * motors_[i].gear) {
            return fault(SafetyCode::JointVelocity);
        }
        if (std::abs(static_cast<double>(m.tau)) >
            cfg_.tau_total_max_rotor) {
            return fault(SafetyCode::JointTorque);
        }
    }

    // 7. 跟踪误差放在最后：前提是状态和指令都已通过范围检查。
    for (int i = 0; i < 2; ++i) {
        if (std::abs(joint_cmd.q_des[i] - state.joint.q[i]) >
            cfg_.tracking_error_max_rad) {
            return fault(SafetyCode::TrackingError);
        }
    }

    return SafetyReport{SafetyLevel::Ok, static_cast<int>(SafetyCode::Ok)};
}

}  // namespace quadruped
