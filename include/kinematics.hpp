#pragma once

#include <array>

#include "config.hpp"

namespace quadruped {
struct LegKinematicsState {
    Vec2 foot{0.0, 0.0};
    Vec2 knee{0.0, 0.0};
    Vec2 passive_q{0.0, 0.0};
    bool valid = false;
};

class LegKinematics {
public:
    explicit LegKinematics(const LegConfig& config);

    const LegConfig& config() const;

    // FK：q -> knee/passive/foot。分支由 config().fk_branch 选择。
    // 失败时 out.valid = false，不保证 out 的其余字段。
    bool fk(const Vec2& q, LegKinematicsState& out) const;

    // IK：foot -> q。分支/奇异/可达性由实现检查。
    // 失败时不修改 q。
    bool ik(const Vec2& foot, Vec2& q) const;

    // 消掉被动关节后的 2x2 有效雅可比，满足 tau = J^T * F。
    // 奇异或 q 非法时返回 false；失败时 out 置零。
    bool jacobian(const Vec2& q, Mat2& out) const;

    // 只检查模型范围 q_min_rad/q_max_rad；NaN 返回 false。
    // limits_valid 是“范围是否已实测”的门控，由 Leg/Safety 负责，
    // 不要把这里的模型范围当成实机硬限位。
    bool inLimits(const Vec2& q) const;

private:
    LegConfig cfg_;
};



//连接底层电机转子空间（编码器原始读数、减速比、零点偏置、转向符号）与上层腿部几何空间（LegKinematics 关节角、足端坐标、雅可比速度映射）
class Leg {
public:
    // rear/front 分别对应 branch 0/1；构造时检查 leg/branch/sign/gear。
    Leg(const LegConfig& config,
        const MotorConfig& rear,
        const MotorConfig& front);

    const LegConfig& config() const;
    const LegKinematics& kinematics() const;
    const MotorConfig& motor(int branch) const;

    //***单次采样映射；内部会选离 zero 最近的等价转子角。
    double rotorFromJoint(int branch, double q_joint) const;
    double jointFromRotor(int branch, double q_rotor) const;

    // 会更新内部单圈展开状态，并填充 joint/foot/foot_vel。
    bool update(const std::array<MotorFeedback, 2>& fb, LegState& out);

    // 只写 q/dq/tau进入电机指令数组 out；kp/kd 由 LegController/Safety 决定
    void toMotor(const JointCommand& cmd,
                 std::array<MotorCommand, 2>& out) const;

    // 重新标定/重新回零后调用，清掉单圈展开历史。
    void reset();

    // 在已知关节角处建立单圈展开参考；标定/回零后调用。
    void setJointReference(const Vec2& q);

    bool zeroValid() const;
    bool limitsValid() const;

private:
    //unwrap 通过对比当前读数与上一拍的差值，还原出连续单调变化的真实累计转子角
    double unwrap(int branch, double q_rotor);

    LegConfig cfg_;
    std::array<MotorConfig, 2> motors_;
    LegKinematics kin_;
    std::array<double, 2> rotor_unwrapped_{0.0, 0.0};
    std::array<bool, 2> rotor_have_last_{false, false};
};


}  // namespace quadruped
