#pragma once

#include <array>
#include <cstdint>
#include <Eigen/Core>
#include <Eigen/Geometry>

namespace quadruped {
    using Scalar = double;
    using Vec2 = Eigen::Matrix<Scalar,2,1>; //列向量
    using Vec3 = Eigen::Matrix<Scalar, 3, 1>;
    using Mat2 = Eigen::Matrix<Scalar, 2, 2>; //矩阵
    using Mat3 = Eigen::Matrix<Scalar, 3, 3>; 
    using Quat = Eigen::Quaternion<Scalar>;   //四元数

    constexpr int kMaxMotors = 8;
    constexpr int kMaxLegs = 4;
    constexpr int kDofPerLeg = 2;

    enum class LegId : uint8_t { FL = 0, FR = 1, RL = 2, RR = 3 };
    constexpr int legIndex(LegId id) { return static_cast<int>(id); }

    enum class ControlMode { JointPos, FootImpedance, FootForce, Damping };
    // 腿控制器策略，不是电机固件的五种指令模式。
    // 固件状态见 MotorFeedback.mode（0=brake, 1=FOC, 2=calibrate）；
    // 位置/速度/阻尼/力矩/零力矩都是 FOC 下 q/dq/tau/kp/kd 的组合，由 Leg::toMotor 映射。
    // JointPos / FootImpedance / FootForce / Damping
    enum class Mode { Idle, Stand, Trot, Fault };
    //空闲，站立，行走，故障
    enum class SafetyLevel { Ok, Clamped, Fault };

    //------------------ 转子侧（hardware_io）------------------

    //实际输出力矩 = tau + kp * (q_desired - q_current) + kd * (dq_desired - dq_current)
    struct MotorCommand      // 下发给电机的控制指令（转子侧）
    {
        float q = 0.0f;
        float dq = 0.0f;     // rad/s, rotor
        float tau = 0.0f;    // N·m, rotor feedforward
        float kp = 0.0f;     // SDK 0–25.599
        float kd = 0.0f;     // SDK 0–25.599

    };

    struct MotorFeedback //电机返回的状态数据
    {
    float q = 0.0f;      // rad, rotor
    float dq = 0.0f;     // rad/s, rotor
    float tau = 0.0f;    // N·m, rotor
    int8_t temp = 0;     // 温度
    uint8_t id = 0;      // 0–14
    uint8_t mode = 0;    // 0 brake, 1 FOC
    uint8_t error = 0;   // 错误码

    bool valid = false;  //忽略丢包帧
    uint64_t stamp_ns = 0; //时间戳
    };

    //------------------ 关节 ------------------
    struct JointState      //关节状态
    {
        Vec2 q{0.0,0.0};  //rad
        Vec2 dq{0.0,0.0}; //rad/s
        Vec2 tau{0.0,0.0};//N.m
    };
    
    struct JointCommand    //关节指令
    {
        Vec2 q_des{0.0, 0.0};
        Vec2 dq_des{0.0, 0.0};
        Vec2 tau_ff{0.0, 0.0}; // N·m, joint side
    };

    struct LegState        //腿部状态
    {
        JointState joint;
        Vec2 foot{0.0, 0.0};      // m, leg plane (x,z), relative to hip
        Vec2 foot_vel{0.0, 0.0};  // m/s
        bool contact = false;
        bool valid = false;
    };
    
    struct LegTarget       //目标指令
    {
        ControlMode mode = ControlMode::JointPos;
        JointCommand joint;       // JointPos
        Vec2 foot{0.0, 0.0};      // m, FootImpedance/FootForce
        Vec2 foot_vel{0.0, 0.0};  // m/s
        Vec2 foot_force{0.0, 0.0};// N
        Scalar kp = 0.0;          // task/software gain
        Scalar kd = 0.0;
    };

    struct LegCommand     //腿部指令
    {
        ControlMode mode = ControlMode::JointPos;
        JointCommand joint;
    };

    //------------------ 整机 ------------------
    struct RobotState
    {
        std::array<LegState,kMaxLegs> legs{};
        Vec3 body_pos{0.0, 0.0, 0.0};     // m, world
        Quat body_quat = Quat::Identity();// world <- body
        Vec3 body_vel{0.0, 0.0, 0.0};     // m/s, world
        Vec3 body_omega{0.0, 0.0, 0.0};   // rad/s, body
        uint64_t stamp_ns = 0;
        uint8_t num_legs = 0;
        bool valid = false;
    };

    struct RobotCommand
    {
        std::array<LegCommand, kMaxLegs> legs{};
        uint8_t num_legs = 0;
    };
    
    // ------------------ 规划/行为/安全 ------------------
    struct GaitParams {
        Scalar period = 0.5;      // s
        Scalar duty = 0.5;
        Scalar lift = 0.04;       // m
        Scalar stride = 0.06;     // m
        std::array<Scalar, kMaxLegs> phase_offset{0.0, 0.5, 0.5, 0.0};
    };

    struct BodySetpoint {
        Scalar height = 0.2253;  // m，髋轴中心离地高度；与 robot.yaml 的 stand_height 同步
        Vec2 vel_xy{0.0, 0.0};    // m/s，水平速度（world x/y，与 RobotState.body_vel 的 x/y 一致）
        Scalar yaw_rate = 0.0;    // rad/s，world z
        Quat attitude = Quat::Identity(); // world <- body，目标姿态
    };

    struct SafetyReport {
        SafetyLevel level = SafetyLevel::Ok;
        int code = 0;
    };

    
    
    
    
    

}
