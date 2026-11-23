#pragma once

#include <array>

#include "config.hpp"
#include "types.hpp"

namespace quadruped {

//--------------------***控制模式***-----------------------
// 只放控制律；SafetyGuard 在 safety.hpp，避免安全检查挤占算法视野。
class LegController {
public:
    LegController(const LegControlConfig& cfg,             // 传入单腿控制配置结构体
                  const std::array<MotorConfig, 2>& motors);// 传入当前腿的两台电机配置数组

    // out.q_des = q_des（目标关节位置）；定点位置控制下 dq_des/tau_ff 清零。
    void jointPos(const Vec2& q_des, JointCommand& out) const;
    // 接收 Leg::toMotor() 转换好的转子空间指令数组，补充填写 out[i].kp/kd。
    void applyFirmwareGains(std::array<MotorCommand, 2>& out) const;

private:
    LegControlConfig cfg_;
    std::array<MotorConfig, 2> motors_;
};

// [TODO] BodyController：站立/步态的机身高度、姿态与力分配（预留）。

}  // namespace quadruped
