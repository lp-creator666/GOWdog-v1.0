#pragma once

#include <array>

#include "config.hpp"
#include "types.hpp"

namespace quadruped {

// 第一版只做关节位置：固件 FOC PD，不在上位机再叠一层位置 PD。
class LegController {
public:
    explicit LegController(const std::array<MotorConfig, kDofPerLeg>& motors);

    void jointPos(const Vec2& q_des, JointCommand& out) const;
    void applyFirmwareGains(
        std::array<MotorCommand, kDofPerLeg>& out) const;

    void footImpedance( const LegState& state,
                        const Vec2& p_des,
                        const Vec2& v_des,
                        const Vec2& F_ff,
                        const Vec2& kp,
                        const Vec2& kd,
                        JointCommand& out) const;

private:
    std::array<MotorConfig, kDofPerLeg> motors_;
};

}  // namespace quadruped
