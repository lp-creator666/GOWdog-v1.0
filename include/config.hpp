#pragma once

#include <array>
#include <cstdint>
#include <stdexcept>
#include <string>

#include "types.hpp"

namespace quadruped{
    class ConfigError: public std::runtime_error{
        public:
        using std::runtime_error::runtime_error;
    };

    struct BusConfig //总线配置
    {
        std::string port;
        int baud = 4000000;
        int timeout_ms = 2;
    };

    struct LegConfig //统一单位
    {
        std::string name;
        LegId id = LegId::FL;
        Vec2 hip_xz{0.0,0.0};           //m

        double L1 = 0.0;               // m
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
        bool limits_valid = false;
        double foot_y = 0.0;           // m，机身系 y：左腿 +，右腿 -（整机 IK 用）
    };
    
    struct MotorConfig 
    {
        int slot = 0;                  // 总线/日志顺序，0..num_motors-1
        int id = 0;                    // 设备 ID，0..14
        LegId leg = LegId::FL;
        int branch = 0;                // 0/1
        int sign = 1;                  // ±1
        double gear = 6.33;
        double zero = 0.0;             // rotor rad
        bool zero_valid = false;
        double kp_sdk = 0.0;           // 0..25.599
        double kd_sdk = 0.0;
        double tau_ff_max_rotor = 0.0; // N·m
    };

    struct SwingConfig 
    {
        double height = 0.0;           // m
        double duration = 0.0;         // s
    };

    struct BenchConfig 
    {
        LegId leg = LegId::FL;
        std::array<int, 2> motor_slots{0, 1};
        double tau_ff_max_rotor = 0.05;
        SwingConfig swing;
    };

    struct GaitConfig 
    {
        double period = 0.5;
        double duty = 0.5;
        double lift = 0.04;
        double stride = 0.06;
        std::array<LegId, kMaxLegs> leg_order{LegId::FL, LegId::FR, LegId::RL, LegId::RR};
        std::array<double, kMaxLegs> phase_offset{0.0, 0.5, 0.5, 0.0};
    };

    struct LegControlConfig 
    {
        ControlMode mode = ControlMode::JointPos;
        double joint_kp = 0.0;
        double joint_kd = 0.0;
        double foot_kp = 0.0;
        double foot_kd = 0.0;
    };

    struct BodyControlConfig 
    {
        double height_kp = 0.0;
        double height_kd = 0.0;
        double attitude_kp = 0.0;
        double attitude_kd = 0.0;
    };

    struct ControlConfig 
    {
        LegControlConfig leg;
        BodyControlConfig body;
    };

    struct ImuConfig 
    {
        bool enabled = false;
        std::string model = "none";
        int rate_hz = 200;
        Vec3 mount_pos{0.0, 0.0, 0.0};
        Vec3 mount_euler_rad{0.0, 0.0, 0.0}; // deg -> rad
    };

    struct SafetyConfig 
    {
        double q_margin_rad = 0.05;
        double dq_max_joint_rad_s = 1.0;
        double tau_total_max_joint = 2.5;
        double tau_total_max_rotor = 0.40;
        double kp_sdk_max = 0.60;
        double kd_sdk_max = 0.02;
        double temp_max = 60.0;
        double tracking_error_max_rad = 0.2;
        int loop_deadline_ms = 10;
    };

    struct LogConfig 
    {
        std::string path = "logs/";
        bool every_cycle = true;
    };

    struct RobotConfig 
    {
        int schema_version = 1;
        std::string name;
        double mass = 0.0;             // kg
        double stand_height = 0.0;     // m
        double loop_hz = 0.0;

        BusConfig bus;

        std::array<LegConfig, kMaxLegs> legs{};
        int num_legs = 0;

        std::array<MotorConfig, kMaxMotors> motors{};
        int num_motors = 0;

        BenchConfig bench;
        GaitConfig gait;
        ControlConfig control;
        ImuConfig imu;
        SafetyConfig safety;
        LogConfig logging;
    };

RobotConfig loadConfig(const std::string& path);
    
}