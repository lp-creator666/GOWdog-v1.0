#pragma once

#include "types.hpp"

namespace quadruped {

struct ImuSample {
    Quat quat = Quat::Identity();          // 机身 FLU 到世界的旋转，WXYZ
    Vec3 rpy = Vec3::Zero();               // 由四元数导出，rad
    Vec3 omega_body = Vec3::Zero();        // 机身坐标，rad/s
    Vec3 acc_body = Vec3::Zero();          // 传感器所在点的比力，机身坐标，m/s²
    uint64_t stamp_us = 0;                // 数据源的采样时刻，仿真使用物理时钟
    uint16_t status = 0;
    bool valid = false;
};

class ImuSource {
public:
    virtual ~ImuSource() = default;

    // 只读取已有样本。无可用样本时清空 out 并返回 false。
    virtual bool latest(ImuSample& out) const = 0;
};

}  // namespace quadruped
