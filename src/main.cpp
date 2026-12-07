#include "bus.hpp"
#include "config.hpp"
#include "controller.hpp"
#include "imu.hpp"
#include "kinematics.hpp"
#include "planner.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace quadruped {
namespace {

constexpr const char* kSimModel = "models/robot/robot_sim.xml";
constexpr double kGravity = 9.81;
constexpr double kStandTime = 1.0;

enum class Mode { Calib, Dog };

struct Options {
    Mode mode = Mode::Dog;
    bool real = false;
    bool sim = false;
    bool view = false;
    double seconds = 6.0;
};

void usage() {
    std::printf(
        "usage:\n"
        "  quadruped calib\n"
        "  quadruped dog --real|--sim [--view] [--seconds S]\n");
}

//命令行参数解析与防呆校验
Options parseArgs(int argc, char** argv) {
    if (argc < 2) {
        usage();
        std::exit(2);
    }
    const std::string mode = argv[1];
    if (mode == "--help" || mode == "-h") {
        usage();
        std::exit(0);
    }

    Options o;
    if (mode == "calib") o.mode = Mode::Calib;
    else if (mode == "dog") o.mode = Mode::Dog;
    else throw std::runtime_error("unknown mode: " + mode);

    for (int i = 2; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--help" || a == "-h") { usage(); std::exit(0); }
        if (a == "--real") o.real = true;
        else if (a == "--sim") o.sim = true;
        else if (a == "--view") o.view = true;
        else if (a == "--seconds") {
            if (++i >= argc) throw std::runtime_error("--seconds needs a number");
            o.seconds = std::stod(argv[i]);
            if (!std::isfinite(o.seconds) || o.seconds <= 0.0)
                throw std::runtime_error("--seconds must be > 0");
        } else throw std::runtime_error("unknown option: " + a);
    }

    if (o.view && !o.sim) throw std::runtime_error("--view requires --sim");
    if (o.mode == Mode::Calib && (o.real || o.sim))
        throw std::runtime_error("calib is real-only");
    if (o.mode == Mode::Dog && o.real == o.sim)
        throw std::runtime_error("dog needs --real or --sim, not both");
    return o;
}

//程序结束或报错时自动关闭总线
struct BusGuard {
    MotorBus* bus;
    ~BusGuard() { if (bus) bus->close(); }
};

//把单条腿的工具（运动学、VMC、摆线）和跨拍记忆（零位、落点、前馈力等）打包在一起。
struct LegRig {
    Leg leg;
    LegController controller;
    LegState state;
    SwingTrajectory swing;

    Vec2 nominal_foot = Vec2::Zero();
    Vec2 stance_foot = Vec2::Zero();
    Vec2 swing_target = Vec2::Zero();
    bool swing_prev = false;

    LegRig(const LegConfig& lc, const MotorConfig& rear, const MotorConfig& front)
        : leg(lc, rear, front), controller({rear, front}) {}
};

// Raibert 落足点使用支撑腿运动学估计的前向速度。
Vec2 raibertTarget(const LegRig& r, const LegConfig& lc,
                   double forward_speed, const RobotConfig& cfg) {
    const double T = cfg.gait.period * cfg.gait.duty;
    const double omega = std::sqrt(kGravity / cfg.stand_height);
    const double ff = (forward_speed / omega) * std::tanh(0.5 * omega * T);

    Vec2 target;
    target.x() = r.nominal_foot.x() + ff +
                 cfg.vmc.raibert_kp * (forward_speed - cfg.vmc.v_ref);
    target.y() = r.nominal_foot.y();

    for (int k = 0; k < 12; ++k) {
        Vec2 q;
        if (r.leg.ik(target, q)) {
            const bool margin =
                q.x() >= lc.q_min_rad[0] + cfg.vmc.ik_margin &&
                q.x() <= lc.q_max_rad[0] - cfg.vmc.ik_margin &&
                q.y() >= lc.q_min_rad[1] + cfg.vmc.ik_margin &&
                q.y() <= lc.q_max_rad[1] - cfg.vmc.ik_margin;
            if (margin) return target;
        }
        target.x() = r.nominal_foot.x() +
                     0.7 * (target.x() - r.nominal_foot.x());
    }
    return r.nominal_foot;
}

//电机反馈转成腿部状态并做关节限位检查q
void updateLegs(std::vector<LegRig>& rigs,
                const std::array<MotorFeedback, kMaxMotors>& fb,
                bool init) {
    for (int i = 0; i < kMaxLegs; ++i) {
        LegRig& r = rigs[i];
        const std::array<MotorFeedback, kDofPerLeg> leg_fb{
            fb[i * kDofPerLeg], fb[i * kDofPerLeg + 1]};
        if (init) r.leg.setRef(Vec2::Zero());
        if (!r.leg.update(leg_fb, r.state))
            throw std::runtime_error("leg " + std::to_string(i) +
                                     ": invalid feedback");
        if (!r.leg.inLimits(r.state.joint.q))
            throw std::runtime_error("leg " + std::to_string(i) +
                                     ": joint limit");
        if (init) {
            r.nominal_foot = r.state.foot;
            r.stance_foot = r.state.foot;
            r.swing_target = r.state.foot;
            r.swing_prev = false;
        }
    }
}

//打开仿真或实机总线，跑“步态调度，摆动/支撑目标，VMC算力矩，收发数据，限位检查”闭环
int runDog(const Options& o, const RobotConfig& cfg) {
    if (!o.sim && !cfg.calibrated)
        throw std::runtime_error("dog: robot.calibrated is false; run calib first");

    constexpr double kFootRadius = 0.018;
    constexpr double kFootClearance = 0.002;
    const double base_z = cfg.stand_height + kFootRadius + kFootClearance;

    std::unique_ptr<MotorBus> bus;
    const ImuSource* imu_source = nullptr;
    if (o.sim) {
        auto sim = makeSimBus(kSimModel, cfg.loop_hz, o.view, base_z);
        imu_source = sim.imu;
        bus = std::move(sim.bus);
        if (!bus) throw std::runtime_error("dog: sim backend not built; use build-sim");
    } else {
        bus = makeUnitreeBus();
    }
    if (!bus->open(cfg.bus, cfg.motors.data(), cfg.num_motors))
        throw std::runtime_error("dog: bus open failed");
    BusGuard guard{bus.get()};

    std::vector<LegRig> rigs;
    rigs.reserve(kMaxLegs);
    for (int i = 0; i < kMaxLegs; ++i) {
        const LegConfig& lc = cfg.legs[i];
        const MotorConfig& rear = cfg.motors[i * kDofPerLeg];
        const MotorConfig& front = cfg.motors[i * kDofPerLeg + 1];
        if (rear.leg != lc.id || rear.branch != 0 ||
            front.leg != lc.id || front.branch != 1)
            throw std::runtime_error("dog: motor order does not match legs");
        rigs.emplace_back(lc, rear, front);
    }

    std::array<MotorCommand, kMaxMotors> cmd{};
    std::array<MotorFeedback, kMaxMotors> fb{};
    BaseState base;
    ImuSample imu;
    if (!bus->exchange(cmd.data(), fb.data(), cfg.num_motors))
        throw std::runtime_error("dog: initial exchange failed");
    updateLegs(rigs, fb, true);

    const BusLimits lim{static_cast<float>(cfg.safety.kp_sdk_max),
                        static_cast<float>(cfg.safety.kd_sdk_max),
                        static_cast<float>(cfg.safety.tau_dog_max_rotor),
                        cfg.safety.temp_max};
    const auto period =
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(1.0 / cfg.loop_hz));
    const auto t0 = std::chrono::steady_clock::now();
    auto next = t0;
    uint64_t cycles = 0;
    uint64_t overruns = 0;
    double tau_max = 0.0;

    const double T_swing = cfg.gait.period * (1.0 - cfg.gait.duty);
    // 重叠相占空比：duty > 0.5 时，前后两个半周期都有一段四脚着地。
    const double overlap = cfg.gait.duty - 0.5;
    // 从重叠相中点起步，起始四条腿的权重都是 0.25，避免站立到步态的第一拍跳变。
    const double phase0 = 0.5 * overlap;
    std::printf("dog: overlap Trot, local VMC, stance-leg speed for foot placement\n");

    while (true) {
        const double t = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - t0).count();
        if (t >= o.seconds) break;

        const bool trot = t >= kStandTime;
        std::array<bool, kMaxLegs> stance{};
        std::array<double, kMaxLegs> phase{};
        std::array<double, kMaxLegs> weights{};
        double weighted_speed = 0.0;
        double speed_weight = 0.0;
        for (int i = 0; i < kMaxLegs; ++i) {
            if (trot) {
                double p = std::fmod((t - kStandTime) / cfg.gait.period +
                                     cfg.gait.phase_offset[i] + phase0, 1.0);
                if (p < 0.0) p += 1.0;
                phase[i] = p;
                stance[i] = p < cfg.gait.duty;
                if (stance[i]) {
                    // 支撑相首尾线性换载，两组对角腿的权重互补。
                    weights[i] = 0.5 * std::min({p, cfg.gait.duty - p, overlap}) / overlap;
                }
            } else {
                stance[i] = true;
                weights[i] = 0.25;
            }

            // 平地无滑移时，支撑足相对髋的前向速度与髋前向速度反号。
            const LegState& state = rigs[i].state;
            if (weights[i] > 0.0 && state.jac_valid && std::isfinite(state.foot_vel.x())) {
                weighted_speed -= weights[i] * state.foot_vel.x();
                speed_weight += weights[i];
            }
        }
        const double forward_speed = speed_weight > 0.0 ? weighted_speed / speed_weight : 0.0;

        for (int i = 0; i < kMaxLegs; ++i) {
            LegRig& r = rigs[i];
            const bool is_swing = trot && !stance[i];

            Vec2 p_des = r.stance_foot;
            Vec2 v_des = Vec2::Zero();

            const double weight = weights[i];

            if (is_swing) {
                if (!r.swing_prev) {
                    const Vec2 target =
                        raibertTarget(r, cfg.legs[i], forward_speed, cfg);
                    if (!r.swing.start(r.state.foot, target,
                                       cfg.gait.swing_height, T_swing))
                        throw std::runtime_error("dog: swing start failed");
                    r.swing_target = target;
                    r.swing_prev = true;
                }
                const double local = (phase[i] - cfg.gait.duty) * cfg.gait.period;
                if (!r.swing.sample(local, p_des, v_des)) {
                    p_des = r.swing_target;
                    v_des = Vec2::Zero();
                }
            } else {
                if (r.swing_prev) {
                    r.stance_foot.x() = r.state.foot.x();
                    r.stance_foot.y() = r.nominal_foot.y();
                    r.swing_prev = false;
                }
                if (trot) {
                    // 触地点不随 v_ref 开环后移；水平力只靠 kd.x 的 -v_ref 速度误差。
                    v_des = Vec2(-cfg.vmc.v_ref, 0.0);
                }
            }

            JointCommand joint;
            std::array<MotorCommand, kDofPerLeg> leg_cmd;
            Vec2 kp = stance[i] ? cfg.vmc.kp_dog : cfg.vmc.kp_swing;
            Vec2 kd = stance[i] ? cfg.vmc.kd_dog : cfg.vmc.kd_swing;
            if (stance[i]) {
                // 站立期保留水平位置刚度；进入 trot 后只靠水平阻尼跟速。
                if (trot) kp.x() = 0.0;
                // 水平阻尼随竖直承重同步卸荷，避免抬脚前脚底打滑。
                kd.x() *= 2.0 * weight;
            }
            r.controller.footImpedance(
                r.state, p_des, v_des,
                Vec2(0.0, -cfg.mass * kGravity * weight), kp, kd, joint);
            r.leg.toMotor(joint, leg_cmd);

            const float kd_sdk = static_cast<float>(cfg.vmc.kd_sdk);
            leg_cmd[0].kp = 0.0f;
            leg_cmd[0].kd = kd_sdk;
            leg_cmd[1].kp = 0.0f;
            leg_cmd[1].kd = kd_sdk;
            cmd[i * kDofPerLeg] = leg_cmd[0];
            cmd[i * kDofPerLeg + 1] = leg_cmd[1];
            tau_max = std::max(
                tau_max,
                std::max(std::abs(static_cast<double>(leg_cmd[0].tau)),
                         std::abs(static_cast<double>(leg_cmd[1].tau))));
        }

        if (!bus->step(cmd.data(), fb.data(), cfg.num_motors, lim))
            throw std::runtime_error("dog: bus or feedback fault");
        updateLegs(rigs, fb, false);
        JointSample joints_at_imu;
        const bool imu_sync_ok = imu_source && imu_source->latest(imu) &&
                                 bus->jointSampleAt(imu.stamp_us, joints_at_imu);
        if (!bus->baseState(base)) base = BaseState{};

        ++cycles;
        next += period;
        if (std::chrono::steady_clock::now() > next) ++overruns;
        std::this_thread::sleep_until(next);

        if ((cycles % 200) == 0) {
            const auto& s = rigs[0].state;
            std::printf("dog: t=%.2f q=(%.3f,%.3f) foot=(%.3f,%.3f) "
                        "vx_leg=%.3f vx_sim=%.3f rpy_rad=(%.2f,%.2f,%.2f) imu_ok=%d imu_sync_ok=%d "
                        "tau=%.3f/%.3f\n",
                        t, s.joint.q.x(), s.joint.q.y(),
                        s.foot.x(), s.foot.y(), forward_speed, base.vel_body.x(),
                        imu.rpy.x(), imu.rpy.y(), imu.rpy.z(),
                        imu.valid ? 1 : 0, imu_sync_ok ? 1 : 0,
                        tau_max, cfg.safety.tau_dog_max_rotor);
            tau_max = 0.0;
        }
    }

    const BusStats st = bus->stats();
    std::printf("dog done: cycles=%llu overruns=%llu errors=%llu\n",
                static_cast<unsigned long long>(cycles),
                static_cast<unsigned long long>(overruns),
                static_cast<unsigned long long>(st.errors));
    return 0;
}

//实机标定工具
int runCalib(const RobotConfig& cfg) {
    std::unique_ptr<MotorBus> bus = makeUnitreeBus();
    if (!bus->open(cfg.bus, cfg.motors.data(), cfg.num_motors))
        throw std::runtime_error("calib: bus open failed");
    BusGuard guard{bus.get()};

    std::printf("calib: put the dog at CAD q=0, legs unloaded, hold still.\n");
    constexpr int kSamples = 200;
    std::array<MotorCommand, kMaxMotors> cmd{};
    std::array<MotorFeedback, kMaxMotors> fb{};
    std::array<double, kMaxMotors> sum{}, lo{}, hi{};
    lo.fill(1e9);
    hi.fill(-1e9);

    for (int k = 0; k < kSamples; ++k) {
        if (!bus->exchange(cmd.data(), fb.data(), cfg.num_motors))
            throw std::runtime_error("calib: exchange failed");
        for (int i = 0; i < cfg.num_motors; ++i) {
            if (!fb[i].valid || fb[i].mode != 1 || fb[i].error != 0 ||
                !std::isfinite(fb[i].q) || fb[i].temp > cfg.safety.temp_max)
                throw std::runtime_error("calib: bad feedback");
            sum[i] += fb[i].q;
            lo[i] = std::min(lo[i], static_cast<double>(fb[i].q));
            hi[i] = std::max(hi[i], static_cast<double>(fb[i].q));
        }
    }

    bool ok = true;
    std::printf("\n// paste into makeConfig() in src/config.cpp:\n");
    for (int i = 0; i < cfg.num_motors; ++i) {
        const double zero = sum[i] / kSamples;
        const double spread = hi[i] - lo[i];
        std::printf("c.motors[%d].zero = %.9f;  // spread=%.6f\n",
                    i, zero, spread);
        if (spread > 0.02) {
            std::fprintf(stderr, "calib: motor %d moved too much\n", i);
            ok = false;
        }
    }
    std::printf("c.calibrated = true;\nThen rebuild before dog --real.\n");
    return ok ? 0 : 2;
}

}  // namespace
}  // namespace quadruped

int main(int argc, char** argv) {
    using namespace quadruped;
    try {
        const Options o = parseArgs(argc, argv);
        RobotConfig cfg = makeConfig();
        if (o.sim) cfg.calibrated = true;
        if (o.mode == Mode::Calib) return runCalib(cfg);
        return runDog(o, cfg);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "quadruped: %s\n", e.what());
        return 2;
    }
}
