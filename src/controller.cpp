#include "controller.hpp"

namespace quadruped {

LegController::LegController(
    const std::array<MotorConfig, kDofPerLeg>& motors)
    : motors_(motors) {}

void LegController::jointPos(const Vec2& q_des, JointCommand& out) const {
    out = JointCommand{};
    out.q_des = q_des;
}

void LegController::applyFirmwareGains(
    std::array<MotorCommand, kDofPerLeg>& out) const {
    for (int i = 0; i < kDofPerLeg; ++i) {
        out[i].kp = static_cast<float>(motors_[i].kp_sdk);
        out[i].kd = static_cast<float>(motors_[i].kd_sdk);
    }
}


void LegController::footImpedance(
    const LegState& state,
    const Vec2& p_des,
    const Vec2& v_des,
    const Vec2& F_ff,
    const Vec2& kp,
    const Vec2& kd,
    JointCommand& out) const {
    out = JointCommand{};

    if (!state.valid || !state.jac_valid) {
        return;
    }

    const Vec2 F = kp.cwiseProduct(p_des - state.foot) +
                   kd.cwiseProduct(v_des - state.foot_vel) +
                   F_ff;

    out.tau_ff = state.J.transpose() * F;
}

}  // namespace quadruped
