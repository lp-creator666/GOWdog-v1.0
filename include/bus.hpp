//--------本安全检查不管关节角度限位；只限幅前馈 tau，不管电机内部 PD 算出的总力矩
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>

#include "config.hpp"
#include "types.hpp"

namespace quadruped {

struct BusStats {
    uint64_t exchanges = 0;
    uint64_t timeouts = 0;
    uint64_t errors = 0;
    uint32_t last_exchange_us = 0;
    uint32_t max_exchange_us = 0;
};


// 总线级硬限幅。关节 q/dq 的限位在 main 里做，不在这里。
struct BusLimits {
    float kp_max = 0.60f;
    float kd_max = 0.02f;
    float tau_rotor_max = 2.00f;
    double temp_max = 60.0;
};

struct BaseState
{
    Vec3 rpy{0.0,0.0,0.0};        // 估计姿态
    Vec3 omega_body{0.0,0.0,0.0}; // 估计角速度
    Vec3 acc_body{0.0,0.0,0.0};   // 估计比力/加速度
    Vec2 vel_body{0.0,0.0};       // 水平面 (vx,vy)，不是 (vx,vz)
    double pos_z = 0.0;           // 机身离地高度
    uint64_t stamp_us = 0;
    bool att_valid = false;       // IMU 姿态是否健康
    bool vel_valid = false;       // 速度估计是否健康

    // 旧接口，P2 迁移完成后删除。
    double yaw = 0.0;
    bool valid = false;
};


class MotorBus {
public:
    virtual ~MotorBus() = default;

    virtual bool open(const BusConfig& bus, const MotorConfig* motors, int n) = 0;
    virtual void close() = 0;
    virtual bool exchange(const MotorCommand* cmd, MotorFeedback* fb, int n) = 0;
    virtual BusStats stats() const = 0;


    virtual bool baseState(BaseState&) const { return false; }

    // 原始/融合 IMU 采样；没有 IMU 的总线返回 false。
    virtual bool imuSample(ImuSample&) const { return false; }

    // 限幅 + 交换 + 反馈检查。失败返回 false；调用方停循环/断使能。
    bool step(MotorCommand* cmd, MotorFeedback* fb, int n,
              const BusLimits& lim) {
        if (!cmd || !fb || n <= 0) return false;//防空指针与非法数量
        for (int i = 0; i < n; ++i) {
            if (!std::isfinite(cmd[i].q) || !std::isfinite(cmd[i].dq) ||
                !std::isfinite(cmd[i].tau) || !std::isfinite(cmd[i].kp) ||
                !std::isfinite(cmd[i].kd)) {
                return false;
            }
            cmd[i].kp = std::max(0.0f, std::min(cmd[i].kp, lim.kp_max));
            cmd[i].kd = std::max(0.0f, std::min(cmd[i].kd, lim.kd_max));
            cmd[i].tau = std::max(-lim.tau_rotor_max,
                                  std::min(cmd[i].tau, lim.tau_rotor_max));
        }//检验算法算出的数值是否合理；限制p,d,tau

        if (!exchange(cmd, fb, n)) return false;//底层通信收发检查（防总线超时或仿真异常

        for (int i = 0; i < n; ++i) {
            if (!fb[i].valid || fb[i].mode != 1 || fb[i].error != 0 ||
                !std::isfinite(fb[i].q) || !std::isfinite(fb[i].dq) ||
                !std::isfinite(fb[i].tau) ||
                static_cast<double>(fb[i].temp) > lim.temp_max) {
                return false;
            }
        }//确保电机正常通信工作
        return true;
    }
};

std::unique_ptr<MotorBus> makeUnitreeBus();

// dog 从 base_z 的站立高度开始；base 为自由关节。
std::unique_ptr<MotorBus> makeSimBus(const std::string& model_path,
                                     double loop_hz, bool view,
                                     double base_z);

}  // namespace quadruped
