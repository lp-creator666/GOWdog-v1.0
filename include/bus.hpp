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
    float tau_rotor_max = 0.40f;
    double temp_max = 60.0;
};

struct BaseState
{
    Vec2 vel_body{0.0,0.0}; //机身航向系速度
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

// air=true 时把 suspension_weld 设为 active；dog=false 时释放。
// dog 从 base_z 的站立高度开始；air 忽略 base_z，用 keyframe 的 0.6 m。
std::unique_ptr<MotorBus> makeSimBus(const std::string& model_path,
                                     double loop_hz, bool view,
                                     bool suspended, double base_z);

}  // namespace quadruped
