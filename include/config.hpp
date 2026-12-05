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

struct GaitConfig {
    double period = 0.55;          // s，一个完整 Trot 周期
    double duty = 0.64;            // 支撑相占比，>0.5 形成四脚重叠
    double swing_height = 0.032;   // m
    std::array<double, kMaxLegs> phase_offset{0.0, 0.5, 0.5, 0.0};
};

// 只保留总线级的硬限幅；不再有独立 SafetyGuard。
struct SafetyConfig {
    double kp_sdk_max = 0.60;
    double kd_sdk_max = 0.02;
    double temp_max = 60.0;
    double tau_dog_max_rotor = 2.00;
};

struct VmcConfig
{
    Vec2 kp_dog{118.0, 448.4};      // 支撑腿：水平软、竖直硬
    Vec2 kd_dog{29.5, 26.0};
    Vec2 kp_swing{354.0, 531.0};    // 摆动腿：更硬的跟踪
    Vec2 kd_swing{11.8, 17.7};
    double kd_sdk = 0.0;        //仿真给0,实机有约0.01

    double raibert_kp = 0.025;
    double v_ref = 0.06;     // m/s
    double ik_margin = 0.05; // rad
};

struct RobotConfig {
    std::string name;
    double mass = 0.0;
    double stand_height = 0.0;
    double loop_hz = 0.0;
    bool calibrated = false;

    BusConfig bus;
    VmcConfig vmc;

    std::array<LegConfig, kMaxLegs> legs{};
    int num_legs = 0;

    std::array<MotorConfig, kMaxMotors> motors{};
    int num_motors = 0;

    GaitConfig gait;
    SafetyConfig safety;
};


RobotConfig makeConfig();

}  // namespace quadruped
