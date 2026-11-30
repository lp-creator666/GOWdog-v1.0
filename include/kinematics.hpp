#pragma once

#include <array>

#include "config.hpp"

namespace quadruped {

class Leg {
public:
    Leg(const LegConfig& cfg, const MotorConfig& rear, const MotorConfig& front);

    // 运动学：关节角 q <-> 足端坐标 foot
    bool fk(const Vec2& q, Vec2& foot, Vec2* knee = nullptr) const;
    bool ik(const Vec2& foot, Vec2& q) const;
    bool jacobian(const Vec2& q, Mat2& J) const;
    Vec2 clampJoint(const Vec2& q) const;

    // 电机收发映射（转子编码器 <-> 关节空间）
    bool update(const std::array<MotorFeedback, 2>& fb, LegState& out);
    void toMotor(const JointCommand& cmd, std::array<MotorCommand, 2>& out) const;

    bool inLimits(const Vec2& q) const;

    void reset();
    void setRef(const Vec2& q);  // 标定后设置绝对零位参考

private:
    double unwrap(int i, double q_rotor);

    LegConfig cfg_;
    std::array<MotorConfig, 2> m_;
    std::array<double, 2> last_rotor_{0.0, 0.0};
    std::array<bool, 2> inited_{false, false};
};

}  // namespace quadruped
