#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include "config.hpp"
#include "controller.hpp"
#include "hardware_io.hpp"
#include "kinematics.hpp"
#include "logger.hpp"
#include "planner.hpp"
#include "safety.hpp"
#include "types.hpp"

using namespace quadruped;

namespace {

struct Options {
    bool feedback = false;
    bool run = false;
    bool calib = false;
    bool calib_damping = false;  // calib 时用电机 kd_sdk 做一点阻尼，默认自由
    bool fake = false;
    bool sim = false;
    std::string sim_model = "models/robot/robot_sim.xml";
    bool swing = false;
    bool no_safety = false;  // 跳过标定门控与 SafetyGuard，仅用于初期台架调试
    double dx = 0.0;
    std::string config = "config/robot.yaml";
    std::string port;
    double seconds = 10.0;
};

Options parse(int argc, char** argv) {
    Options o;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--feedback") {
            o.feedback = true;
        } else if (a == "--run") {
            o.run = true;
        } else if (a == "--calib") {
            o.calib = true;
        } else if (a == "--calib-damping") {
            o.calib_damping = true;
        } else if (a == "--fake") {
            o.fake = true;
        } else if (a == "--sim") {
            o.sim = true;
        } else if (a == "--sim-model") {
            if (++i >= argc) throw std::runtime_error("--sim-model needs a path");
            o.sim_model = argv[i];
        } else if (a == "--swing") {
            o.swing = true;
        } else if (a == "--no-safety") {
            o.no_safety = true;
        } else if (a == "--dx") {
            if (++i >= argc) throw std::runtime_error("--dx needs a number");
            o.dx = std::stod(argv[i]);
            if (!std::isfinite(o.dx)) {
                throw std::runtime_error("--dx must be finite");
            }
        } else if (a == "--config") {
            if (++i >= argc) throw std::runtime_error("--config needs a path");
            o.config = argv[i];
        } else if (a == "--port") {
            if (++i >= argc) throw std::runtime_error("--port needs a device");
            o.port = argv[i];
        } else if (a == "--seconds") {
            if (++i >= argc) throw std::runtime_error("--seconds needs a number");
            o.seconds = std::stod(argv[i]);
            if (!std::isfinite(o.seconds) || o.seconds <= 0.0) {
                throw std::runtime_error("--seconds must be finite and > 0");
            }
        } else if (a == "--help") {
            std::puts("usage: bench_main (--feedback | --calib | --run) "
                      "[--fake | --sim [--sim-model PATH]] "
                      "[--calib-damping] [--swing] [--dx M] [--no-safety] "
                      "[--config path] [--port dev] [--seconds N]");
            std::exit(0);
        } else {
            throw std::runtime_error("invalid argument: " + a);
        }
    }
    const int modes = static_cast<int>(o.feedback) + static_cast<int>(o.calib) +
                      static_cast<int>(o.run);
    if (modes != 1) {
        throw std::runtime_error("specify exactly one of --feedback, --calib, --run");
    }
    if (o.calib_damping && !o.calib) {
        throw std::runtime_error("--calib-damping requires --calib");
    }
    if (o.sim && !o.run) {
        throw std::runtime_error("--sim requires --run");
    }
    if (o.sim && o.fake) {
        throw std::runtime_error("--sim and --fake are mutually exclusive");
    }
    if (o.swing && !o.run) {
        throw std::runtime_error("--swing requires --run");
    }
    if (o.no_safety && !o.run) {
        throw std::runtime_error("--no-safety requires --run");
    }
    return o;
}

// 200 Hz 周期控制小工具
struct RateLoop {
    using Clock = std::chrono::steady_clock;
    Clock::time_point t0 = Clock::now();
    Clock::duration period;
    Clock::time_point next = t0;
    Clock::time_point t_end;
    uint64_t seq = 0;
    uint64_t overruns = 0;

    RateLoop(double hz, double seconds)
        : period(std::chrono::duration_cast<Clock::duration>(
              std::chrono::duration<double>(1.0 / hz))),
          t_end(t0 + std::chrono::duration_cast<Clock::duration>(
                         std::chrono::duration<double>(seconds))) {}

    bool running() const { return Clock::now() < t_end; }

    void sleep() {
        ++seq;
        next += period;
        if (next < Clock::now()) {
            ++overruns;
            next = Clock::now();
        } else {
            std::this_thread::sleep_until(next);
        }
    }

    double actualHz() const {
        const double dt = std::chrono::duration<double>(Clock::now() - t0).count();
        return dt > 0.0 ? static_cast<double>(seq) / dt : 0.0;
    }
};

std::array<MotorConfig, 2> loadBenchMotors(const RobotConfig& cfg) {
    std::array<MotorConfig, 2> motors{};
    for (int i = 0; i < 2; ++i) {
        const int slot = cfg.bench.motor_slots[i];
        if (slot < 0 || slot >= cfg.num_motors) {
            throw std::runtime_error("bench.motor_slots out of range");
        }
        motors[i] = cfg.motors[slot];
    }
    return motors;
}

bool writeLog(Logger& log, uint64_t seq, const std::array<MotorFeedback, 2>& fb) {
    LogRecord r{};
    r.t_ns = nowNs() - log.startNs();
    r.seq = seq;
    r.n = 2;
    for (int i = 0; i < 2; ++i) {
        if (fb[i].valid) r.valid_mask |= static_cast<uint16_t>(1u << i);
        r.fb[i] = fb[i];
    }
    return log.write(r);
}

//--------calib 装配零位标定
int runCalib(const Options& opt, RobotConfig& cfg) {
    if (!(cfg.loop_hz > 0.0)) {
        std::fprintf(stderr, "robot.loop_hz must be > 0\n");
        return 1;
    }

    auto motors = loadBenchMotors(cfg);
    auto bus = opt.fake ? makeFakeBus() : makeUnitreeBus();
    if (!bus->open(cfg.bus, motors.data(), 2)) {
        std::fprintf(stderr, "bus open failed\n");
        return 1;
    }

    const bool damping = opt.calib_damping;
    std::printf("calib: leg=%s slots=[%d,%d] fake=%d damping=%d\n",
                cfg.legs[legIndex(cfg.bench.leg)].name.c_str(),
                cfg.bench.motor_slots[0], cfg.bench.motor_slots[1],
                opt.fake ? 1 : 0, damping ? 1 : 0);
    std::printf("请把腿摆到装配零位 q=0，电机卸力/悬空，保持静止...\n");

    // 只采当前姿态，不自动扫行程；M8010 单圈编码器的断电歧义
    // 仍要靠人工把腿摆回装配零位来消除。
    constexpr int kSamples = 200;
    const auto period = std::chrono::duration<double>(1.0 / cfg.loop_hz);
    std::array<MotorCommand, 2> cmd{};
    for (int i = 0; i < 2; ++i) {
        // FOC + kp=0：默认 kd=0 是自由状态；--calib-damping 用配置里的
        // 小 kd_sdk 提供一点阻尼，不改变 q 读数。
        cmd[i].kp = 0.0f;
        cmd[i].kd = damping ? static_cast<float>(motors[i].kd_sdk) : 0.0f;
    }
    std::array<MotorFeedback, 2> fb{};

    // 上电/重新打开总线后，先等首帧进入 FOC。模式位随每一帧命令下发，
    // 没有单独的“恢复模式”接口；等待只是为了不让过渡帧进入平均。
    bool focused = false;
    for (int n = 0; n < 20 && !focused; ++n) {
        const bool ok = bus->exchange(cmd.data(), fb.data(), 2);
        focused = ok && fb[0].valid && fb[1].valid && fb[0].mode == 1 &&
                  fb[1].mode == 1;
        if (!focused) std::this_thread::sleep_for(period);
    }
    if (!focused) {
        std::fprintf(stderr,
                     "calib: 电机未进入 FOC（可能是上电默认锁定/总线异常），"
                     "检查供电、ID、模式后重试\n");
        bus->close();
        return 1;
    }
    std::printf("calib: FOC ready, kd=[%.3f %.3f] (0 表示自由)\n",
                static_cast<double>(cmd[0].kd),
                static_cast<double>(cmd[1].kd));

    std::array<double, 2> sum{0.0, 0.0};
    std::array<double, 2> lo{0.0, 0.0};
    std::array<double, 2> hi{0.0, 0.0};
    bool first = true;

    for (int n = 0; n < kSamples; ++n) {
        if (!bus->exchange(cmd.data(), fb.data(), 2)) {
            std::fprintf(stderr, "calib: bus exchange failed at sample=%d\n", n);
            bus->close();
            return 1;
        }
        for (int i = 0; i < 2; ++i) {
            if (!fb[i].valid || !std::isfinite(fb[i].q) || fb[i].mode != 1 ||
                fb[i].error != 0 ||
                static_cast<double>(fb[i].temp) > cfg.safety.temp_max) {
                std::fprintf(stderr,
                             "calib: motor slot=%d invalid (valid=%d q=%.4f "
                             "mode=%d err=%d temp=%d)\n",
                             cfg.bench.motor_slots[i], fb[i].valid ? 1 : 0,
                             fb[i].q, static_cast<int>(fb[i].mode),
                             static_cast<int>(fb[i].error),
                             static_cast<int>(fb[i].temp));
                bus->close();
                return 1;
            }
            const double q_raw = static_cast<double>(fb[i].q);
            sum[i] += q_raw;
            if (first) {
                lo[i] = hi[i] = q_raw;
            } else {
                lo[i] = std::min(lo[i], q_raw);
                hi[i] = std::max(hi[i], q_raw);
            }
        }
        first = false;
        if ((n + 1) % 50 == 0) {
            std::printf("calib: %d/%d\n", n + 1, kSamples);
        }
        std::this_thread::sleep_for(period);
    }

    std::printf("\n--- 零位结果 ---\n");
    for (int i = 0; i < 2; ++i) {
        const double spread = hi[i] - lo[i];
        if (spread > 0.02) {
            std::fprintf(stderr,
                         "calib: motor slot=%d moved during capture "
                         "(spread=%.4f rad), 请静止后重试\n",
                         cfg.bench.motor_slots[i], spread);
            bus->close();
            return 1;
        }
        const double zero = sum[i] / static_cast<double>(kSamples);
        std::printf(
            "  - slot: %d\n"
            "    id: %d\n"
            "    zero: %.9f\n"
            "    zero_valid: true\n",
            cfg.bench.motor_slots[i], motors[i].id, zero);
        std::printf("    # spread=%.5f rad\n", spread);
    }
    std::printf(
        "把上面的 zero 填回 config/robot.yaml 对应 motors；"
        "limits 仍需另测，limits_valid 暂不要改 true。\n");

    bus->close();
    return 0;
}

//--------feeedback 通信与传感器测试
int runFeedback(const Options& opt, RobotConfig& cfg) {
    if (!(cfg.loop_hz > 0.0)) {
        std::fprintf(stderr, "robot.loop_hz must be > 0\n");
        return 1;
    }

    auto motors = loadBenchMotors(cfg);
    auto bus = opt.fake ? makeFakeBus() : makeUnitreeBus();
    if (!bus->open(cfg.bus, motors.data(), 2)) {
        std::fprintf(stderr, "bus open failed\n");
        return 1;
    }

    Logger log;
    const auto log_path = std::filesystem::path(cfg.logging.path) / "feedback.bin";
    if (!log.open(log_path.string(), 2, static_cast<uint32_t>(cfg.loop_hz))) {
        std::fprintf(stderr, "log open failed: %s\n", log_path.string().c_str());
        bus->close();
        return 1;
    }

    std::array<MotorCommand, 2> cmd{};
    std::array<MotorFeedback, 2> fb{};
    RateLoop loop(cfg.loop_hz, opt.seconds);

    while (loop.running()) {
        if (!bus->exchange(cmd.data(), fb.data(), 2)) {
            std::fprintf(stderr, "bus exchange failed at seq=%llu\n",
                         static_cast<unsigned long long>(loop.seq));
            log.close();
            bus->close();
            return 1;
        }
        if (!writeLog(log, loop.seq, fb)) {
            std::fprintf(stderr, "log write failed at seq=%llu\n",
                         static_cast<unsigned long long>(loop.seq));
            log.close();
            bus->close();
            return 1;
        }

        if (loop.seq % 200 == 0) {
            std::printf("seq=%llu | m0 q=%.4f T=%d v=%d | m1 q=%.4f T=%d v=%d\n",
                        static_cast<unsigned long long>(loop.seq),
                        fb[0].q, static_cast<int>(fb[0].temp), fb[0].valid ? 1 : 0,
                        fb[1].q, static_cast<int>(fb[1].temp), fb[1].valid ? 1 : 0);
        }
        loop.sleep();
    }

    std::printf("done: cycles=%llu overruns=%llu hz=%.1f\n",
                static_cast<unsigned long long>(loop.seq),
                static_cast<unsigned long long>(loop.overruns), loop.actualHz());
    log.close();
    bus->close();
    return 0;
}


//--------run 摆动项测试
int runRun(const Options& opt, RobotConfig& cfg) {
    if (!(cfg.loop_hz > 0.0)) {
        std::fprintf(stderr, "robot.loop_hz must be > 0\n");
        return 1;
    }

    auto motors = loadBenchMotors(cfg);
    LegConfig leg_cfg = cfg.legs[legIndex(cfg.bench.leg)];

    if (opt.swing && opt.seconds <= cfg.bench.swing.duration) {
        std::fprintf(stderr, "--seconds must exceed swing duration %.3f\n",
                     cfg.bench.swing.duration);
        return 1;
    }

    // --fake/--sim 或 --no-safety 时跳过标定门控；fake/sim 同时把 zero 置 0。
    if (opt.fake || opt.sim || opt.no_safety) {
        leg_cfg.limits_valid = true;
        for (auto& m : motors) m.zero_valid = true;
    }
    if (opt.fake || opt.sim) {
        for (auto& m : motors) m.zero = 0.0;
    }
    if (opt.no_safety && !opt.fake && !opt.sim) {
        std::fprintf(stderr,
                     "WARNING: --no-safety: 标定门控与 SafetyGuard 已关闭，"
                     "仅限单腿悬空、低增益、有人守急停的台架调试\n");
    }
    if (!opt.fake && !opt.no_safety &&
        (!leg_cfg.limits_valid || !motors[0].zero_valid || !motors[1].zero_valid)) {
        std::fprintf(stderr, "未标定: 请先标定或加 --no-safety / --fake\n");
        return 2;
    }

    Leg leg(leg_cfg, motors[0], motors[1]);
    if (opt.fake || opt.sim) leg.setJointReference(Vec2::Zero());

    LegController controller(cfg.control.leg, motors);
    SafetyGuard safety(leg_cfg, motors, cfg.safety);

    std::unique_ptr<MotorBus> bus;
    if (opt.fake) {
        bus = makeFakeBus();
    } else if (opt.sim) {
        bus = makeSimBus(opt.sim_model, cfg.loop_hz);
        if (!bus) {
            std::fprintf(stderr,
                         "--sim: this binary was built without "
                         "QUADRUPED_WITH_SIM; use build-sim\n");
            return 2;
        }
    } else {
        bus = makeUnitreeBus();
    }
    if (!bus->open(cfg.bus, motors.data(), 2)) {
        std::fprintf(stderr, "bus open failed\n");
        return 1;
    }

    Logger log;
    const auto log_path = std::filesystem::path(cfg.logging.path) / "run.bin";
    if (!log.open(log_path.string(), 2, static_cast<uint32_t>(cfg.loop_hz))) {
        std::fprintf(stderr, "log open failed: %s\n", log_path.string().c_str());
        bus->close();
        return 1;
    }

    std::array<MotorCommand, 2> cmd{};
    std::array<MotorFeedback, 2> fb{};
    JointCommand joint_cmd{};
    LegState state{};

    Vec2 q_target = Vec2::Zero();
    Vec2 q_hold = Vec2::Zero();
    SwingTrajectory swing;//--------feeedback
    bool swing_started = false;
    RateLoop::Clock::time_point swing_t0{};

    // 首拍指令准备
    controller.jointPos(q_target, joint_cmd);
    leg.toMotor(joint_cmd, cmd);
    controller.applyFirmwareGains(cmd);

    RateLoop loop(cfg.loop_hz, opt.seconds);
    bool ok = true;

    while (loop.running()) {
        const auto now = RateLoop::Clock::now();

        // 1. 收发报文 + 状态解算
        if (!bus->exchange(cmd.data(), fb.data(), 2) || !leg.update(fb, state)) {
            std::fprintf(stderr, "comm/state invalid at seq=%llu\n",
                         static_cast<unsigned long long>(loop.seq));
            ok = false;
            break;
        }
        if (!writeLog(log, loop.seq, fb)) {
            std::fprintf(stderr, "log write failed at seq=%llu\n",
                         static_cast<unsigned long long>(loop.seq));
            ok = false;
            break;
        }

        // 2. 轨迹规划（如果开启 --swing）
        if (opt.swing) {
            if (!swing_started) {
                const Vec2 end = state.foot + Vec2(opt.dx, 0.0);
                if (!swing.start(state.foot, end,
                                 cfg.bench.swing.height,
                                 cfg.bench.swing.duration) ||
                    !leg.kinematics().ik(end, q_hold) ||
                    !leg.kinematics().inLimits(q_hold)) {
                    std::fprintf(stderr, "swing init/end IK failed\n");
                    ok = false;
                    break;
                }
                swing_t0 = now;
                swing_started = true;
            }

            const double t =
                std::chrono::duration<double>(now - swing_t0).count();
            if (t <= swing.duration()) {
                Vec2 foot_des, foot_vel;
                if (!swing.sample(t, foot_des, foot_vel) ||
                    !leg.kinematics().ik(foot_des, q_target) ||
                    !leg.kinematics().inLimits(q_target)) {
                    std::fprintf(stderr, "swing IK failed at t=%.3f\n", t);
                    ok = false;
                    break;
                }
            } else {
                q_target = q_hold;
            }
        }

        // 3. 控制律 + 换算 + 增益注入
        controller.jointPos(q_target, joint_cmd);
        leg.toMotor(joint_cmd, cmd);
        controller.applyFirmwareGains(cmd);

        // 4. 安全门卫（--no-safety 时跳过）
        if (!opt.no_safety) {
            const SafetyReport rep = safety.check(state, fb, joint_cmd, cmd, nowNs());
            if (rep.level != SafetyLevel::Ok) {
                std::fprintf(stderr, "safety fault code=%d at seq=%llu\n",
                             rep.code, static_cast<unsigned long long>(loop.seq));
                ok = false;
                break;
            }
        }

        if (loop.seq % 200 == 0) {
            std::printf("seq=%llu q=[%.3f %.3f] q_des=[%.3f %.3f] foot=[%.3f %.3f]\n",
                        static_cast<unsigned long long>(loop.seq),
                        state.joint.q[0], state.joint.q[1],
                        joint_cmd.q_des[0], joint_cmd.q_des[1],
                        state.foot[0], state.foot[1]);
        }
        loop.sleep();
    }

    // 退出前发一帧零力矩/零增益指令让电机卸力
    std::array<MotorCommand, 2> stop_cmd{};
    if (!bus->exchange(stop_cmd.data(), fb.data(), 2)) {
        std::fprintf(stderr, "stop command exchange failed\n");
        ok = false;
    }

    std::printf("done: ok=%d cycles=%llu overruns=%llu hz=%.1f final_foot=[%.3f %.3f]\n",
                ok ? 1 : 0, static_cast<unsigned long long>(loop.seq),
                static_cast<unsigned long long>(loop.overruns),
                loop.actualHz(), state.foot[0], state.foot[1]);
    log.close();
    bus->close();
    return ok ? 0 : 1;
}

}  // namespace

int main(int argc, char** argv) {
    try {
        const Options opt = parse(argc, argv);
        RobotConfig cfg = loadConfig(opt.config);
        if (!opt.port.empty()) cfg.bus.port = opt.port;
        if (opt.feedback) return runFeedback(opt, cfg);
        if (opt.calib) return runCalib(opt, cfg);
        return runRun(opt, cfg);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "bench_main: %s\n", e.what());
        return 2;
    }
}
