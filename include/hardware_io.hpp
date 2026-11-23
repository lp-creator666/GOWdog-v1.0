#pragma once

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

// 统一的电机总线：一次 exchange 发当前命令、收当前反馈。
// 转子侧接口；sign/gear/zero 的关节换算在 kinematics::Leg 里做。
class MotorBus {
public:
    virtual ~MotorBus() = default;

    virtual bool open(const BusConfig& bus, const MotorConfig* motors, int n) = 0;
    virtual void close() = 0;
    virtual bool exchange(const MotorCommand* cmd, MotorFeedback* fb, int n) = 0;
    virtual BusStats stats() const = 0;
};

std::unique_ptr<MotorBus> makeUnitreeBus();
std::unique_ptr<MotorBus> makeFakeBus();

// 仿真后端：模型里的 8 个 motor actuator 直接吃关节力矩。
// 没有编译 QUADRUPED_WITH_SIM 时返回 nullptr。
std::unique_ptr<MotorBus> makeSimBus(const std::string& model_path,
                                     double loop_hz);

} // namespace quadruped
