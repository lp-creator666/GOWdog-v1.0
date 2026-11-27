#pragma once

#include <array>
#include <stdexcept>
#include <string>
#include <vector>

#include "types.hpp"

namespace quadruped {

class ConfigError : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

struct BusConfig {
    // USB-4×RS485：4 条通道，每条挂 2 台（FL/FR/RL/RR 各一条）。
    std::vector<std::string> ports;
    int baud = 4000000;
    int timeout_ms = 2;
};

struct LegConfig {
    std::string name;
    LegId id = LegId::FL;
    Vec2 hip_xz{0.0, 0.0};

    double L1 = 0.0;
    double L2 = 0.0;
    double Lf = 0.0;

    std::array<double, 2> alpha_rad{0.0, 0.0};
    std::array<double, 2> beta_rad{0.0, 0.0};
    double gamma_rad = 0.0;
    std::array<int, 2> axis_sign{1, 1};
    int fk_branch = 1;
    std::array<int, 2> ik_branch{1, 1};
    std::array<double, 2> q_min_rad{0.0, 0.0};
    std::array<double, 2> q_max_rad{0.0, 0.0};
    double foot_y = 0.0;
};

struct MotorConfig {
    int slot = 0;
    int id = 0;
    int port = 0;  // bus.ports 下标 0..3
    LegId leg = LegId::FL;
    int branch = 0;
    int sign = 1;
    double gear = 6.33;
    double zero = 0.0;
    double kp_sdk = 0.0;
    double kd_sdk = 0.0;
};

// 单腿摆动参数：air 模式直接复用。
struct GaitConfig {
    double swing_height = 0.045;
    double swing_duration = 2.8;
    double stride = 0.06;
    std::array<double, kMaxLegs> phase_offset{0.0, 0.5, 0.5, 0.0};
};

// 只保留总线级的硬限幅；不再有独立 SafetyGuard。
struct SafetyConfig {
    double kp_sdk_max = 0.60;
    double kd_sdk_max = 0.02;
    double temp_max = 60.0;
    double tau_air_max_rotor = 0.12;
    double tau_dog_max_rotor = 0.40;
};

struct RobotConfig {
    std::string name;
    double mass = 0.0;
    double stand_height = 0.0;
    double loop_hz = 0.0;
    bool calibrated = false;

    BusConfig bus;

    std::array<LegConfig, kMaxLegs> legs{};
    int num_legs = 0;

    std::array<MotorConfig, kMaxMotors> motors{};
    int num_motors = 0;

    GaitConfig gait;
    SafetyConfig safety;
};

RobotConfig makeConfig();

}  // namespace quadruped
