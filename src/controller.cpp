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

}  // namespace quadruped
