#include "config.hpp"

#include <cmath>

namespace quadruped {
namespace {

constexpr double kPi = 3.14159265358979323846;

double rad(double deg) { return deg * kPi / 180.0; }

LegConfig makeLeg(const char* name, LegId id, double hip_x, double Lf,
                  double a0, double a1, double b0, double b1, double gamma,
                  int axis0, int axis1, int fk, int ik0, int ik1,
                  double foot_y) {
    LegConfig l;
    l.name = name;
    l.id = id;
    l.hip_xz = Vec2(hip_x, 0.0); //髋关节和脚尖相对机身中心点的安装位置

    l.L1 = 0.135;
    l.L2 = 0.260;
    l.Lf = Lf;
    //L1大腿；L2小腿；Lf是后膝关节到脚尖球心的总长度

    l.alpha_rad = {rad(a0), rad(a1)};
    l.beta_rad = {rad(b0), rad(b1)};
    l.gamma_rad = rad(gamma);
    //机械零位时，大腿，小腿，后膝关节到脚尖连线的初始绝对角度

    l.axis_sign = {axis0, axis1};//电机正转与平面角度增减的方向关系
    l.fk_branch = fk;
    l.ik_branch = {ik0, ik1};
    //五连杆双圆求交时的膝盖弯曲方向

    l.q_min_rad = {-1.57, -1.57};
    l.q_max_rad = {1.57, 1.57};
    //两根主动大腿的软件摆角上限
    l.foot_y = foot_y;
    return l;
}

MotorConfig makeMotor(int slot, int port, LegId leg, int branch, int sign) {
    MotorConfig m;
    m.slot = slot;//程序数组下标
    m.id = slot;
    m.port = port;
    m.leg = leg;
    m.branch = branch;
    m.sign = sign;
    m.gear = 6.33;
    m.zero = 0.0;

    m.kp_sdk = 0.45;
    m.kd_sdk = 0.02;
    //电机固件内环默认的转子侧刚度与阻尼
    return m;
}

}  // namespace

RobotConfig makeConfig() {
    RobotConfig c;
    c.name = "gow_dog";
    c.mass = 8.108;
    c.stand_height = 0.2253;//髋关节离地高度
    c.loop_hz = 200.0;
    c.calibrated = false;

    c.bus.ports = {
        "/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTC15MUA-if03-port0",
        "/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTC15MUA-if03-port1",
        "/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTC15MUA-if03-port2",
        "/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FTC15MUA-if03-port3",
    };
    c.bus.baud = 4000000;
    c.bus.timeout_ms = 2;

    c.legs = {{
        makeLeg("FL", LegId::FL, 0.23513, 0.27841,
                3.105, 166.749, -126.000, -64.145, -123.342,
                1, 1, 1, 1, -1, 0.13791),
        makeLeg("FR", LegId::FR, 0.23538, 0.27855,
                3.037, 166.632, -126.110, -64.281, -123.446,
                -1, -1, 1, 1, -1, -0.13709),
        makeLeg("RL", LegId::RL, -0.23537, 0.27855,
                176.963, 13.368, -53.890, -115.719, -56.554,
                1, 1, -1, -1, 1, 0.13709),
        makeLeg("RR", LegId::RR, -0.23512, 0.27841,
                176.894, 13.251, -54.000, -115.855, -56.658,
                -1, -1, -1, -1, 1, -0.13791),
    }};
    c.num_legs = 4;

    c.motors = {{
        makeMotor(0, 0, LegId::FL, 0, 1),
        makeMotor(1, 0, LegId::FL, 1, -1),
        makeMotor(2, 1, LegId::FR, 0, 1),
        makeMotor(3, 1, LegId::FR, 1, -1),
        makeMotor(4, 2, LegId::RL, 0, 1),
        makeMotor(5, 2, LegId::RL, 1, -1),
        makeMotor(6, 3, LegId::RR, 0, 1),
        makeMotor(7, 3, LegId::RR, 1, -1),
    }};
    c.num_motors = 8;

// ===== 日常调试 =====
    constexpr double t_swing = 0.20;      // 单腿摆动时间，s
    constexpr double t_overlap = 0.10;    // 四脚同时着地的重叠时间，s
    constexpr double step_length = 0.07;  // 单次抬腿前迈距离，m（原第110行）
    constexpr double swing_height = 0.035;

    const double period = 2.0 * (t_swing + t_overlap);
    const double duty = (t_swing + 2.0 * t_overlap) / period;
    const double t_stance = period * duty;
    const double v_ref = step_length / t_stance;  // 新增：自动换算目标速度
    const double omega = std::sqrt(9.81 / c.stand_height);
    const double raibert_kp =
        0.5 / (omega * std::sinh(omega * t_stance));

    c.gait.period = period;
    c.gait.duty = duty;
    c.gait.swing_height = swing_height;
    c.gait.swing_duration = 0.30; // air 模式使用
    c.gait.stride = 0.05;         // air 模式使用
    c.gait.phase_offset = {0.0, 0.5, 0.5, 0.0};

    c.safety.kp_sdk_max = 0.60;
    c.safety.kd_sdk_max = 0.02;
    //允许下发给电机固件的最大刚度和阻尼天花板
    c.safety.temp_max = 60.0;
    c.safety.tau_air_max_rotor = 0.12;//悬空模式转子最大力矩
    c.safety.tau_dog_max_rotor = 0.40;//落地模式转子最大力矩

    c.vmc.kp_air = {80.0, 80.0};
    c.vmc.kd_air = {4.0, 4.0};

    c.vmc.kp_dog = {100.0, 380.0};
    c.vmc.kd_dog = {10.0, 22.0};
    c.vmc.kp_swing = {300.0, 450.0};
    c.vmc.kd_swing = {10.0, 15.0};
    c.vmc.kd_sdk = 0.0;   // 仿真
    c.vmc.raibert_kp = raibert_kp;
    c.vmc.v_ref = v_ref;
    c.vmc.ik_margin = 0.05;

    return c;
}

}  // namespace quadruped
