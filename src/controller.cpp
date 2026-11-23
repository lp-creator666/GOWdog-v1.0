#include "controller.hpp"

namespace quadruped {

LegController::LegController(const LegControlConfig& cfg,
                             const std::array<MotorConfig, 2>& motors)
    : cfg_(cfg), motors_(motors) {}

void LegController::jointPos(const Vec2& q_des, JointCommand& out) const {
    out.q_des = q_des;
    out.dq_des.setZero();
    out.tau_ff.setZero();
}

void LegController::applyFirmwareGains(
    std::array<MotorCommand, 2>& out) const {
    // joint_pos 只走固件 PD，tau 保持 0；软件 PD 留给后续模式，避免叠加。
    if (cfg_.mode != ControlMode::JointPos) return;
    for (int i = 0; i < 2; ++i) {
        out[i].kp = static_cast<float>(motors_[i].kp_sdk);
        out[i].kd = static_cast<float>(motors_[i].kd_sdk);
    }
}

}  // namespace quadruped
