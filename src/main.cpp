#include "bus.hpp"
#include "config.hpp"
#include "controller.hpp"
#include "kinematics.hpp"
#include "planner.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace quadruped {
namespace {

constexpr const char* kSimModel = "models/robot/robot_sim.xml";

enum class Mode { Calib, Air, Dog };

struct Options {
    Mode mode = Mode::Air;
    bool real = false;
    bool sim = false;
    bool view = false;
    double seconds = 6.0;
};

void usage() {
    std::printf(
        "usage:\n"
        "  quadruped calib\n"
        "  quadruped air  --real|--sim [--view] [--seconds S]\n"
        "  quadruped dog  --real|--sim [--view] [--seconds S]\n"
        "\n"
        "  calib: 8 motors at CAD zero, capture zero values, print C++ values.\n"
        "  air:   8 motors, base suspended, four-leg swing test.\n"
        "  dog:   8 motors, base free, damping only (VMC later).\n");
}

Options parseArgs(int argc, char** argv) {
    if (argc < 2) {
        usage();
        std::exit(2);
    }

    Options o;
    const std::string mode = argv[1];
    if (mode == "calib") {
        o.mode = Mode::Calib;
    } else if (mode == "air") {
        o.mode = Mode::Air;
    } else if (mode == "dog") {
        o.mode = Mode::Dog;
    } else if (mode == "--help" || mode == "-h") {
        usage();
        std::exit(0);
    } else {
        throw std::runtime_error("unknown mode: " + mode);
    }

    for (int i = 2; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--help" || a == "-h") {
            usage();
            std::exit(0);
        } else if (a == "--real") {
            o.real = true;
        } else if (a == "--sim") {
            o.sim = true;
        } else if (a == "--view") {
            o.view = true;
        } else if (a == "--seconds") {
            if (++i >= argc) throw std::runtime_error("--seconds needs a number");
            o.seconds = std::stod(argv[i]);
            if (!std::isfinite(o.seconds) || o.seconds <= 0.0) {
                throw std::runtime_error("--seconds must be > 0");
            }
        } else {
            throw std::runtime_error("unknown option: " + a);
        }
    }

    if (o.view && !o.sim) throw std::runtime_error("--view requires --sim");
    if (o.mode == Mode::Calib) {
        if (o.real || o.sim) throw std::runtime_error("calib is real-only");
    } else if (o.real == o.sim) {
        throw std::runtime_error("air/dog need exactly one of --real/--sim");
    }
    return o;
}

struct LegRig {
    Leg leg;
    LegController controller;
    LegState state;
    JointCommand joint;
    std::array<MotorCommand, kDofPerLeg> cmd;
    std::array<MotorFeedback, kDofPerLeg> fb;
    SwingTrajectory swing;
    Vec2 q_hold = Vec2::Zero();
    double swing_start_s = 0.0;

    LegRig(const LegConfig& lc, const MotorConfig& rear, const MotorConfig& front)
        : leg(lc, rear, front), controller({rear, front}) {}
};

std::vector<LegRig> makeRigs(const RobotConfig& cfg) {
    std::vector<LegRig> rigs;
    rigs.reserve(kMaxLegs);
    for (int i = 0; i < kMaxLegs; ++i) {
        const LegConfig& lc = cfg.legs[i];
        const MotorConfig& rear = cfg.motors[i * kDofPerLeg];
        const MotorConfig& front = cfg.motors[i * kDofPerLeg + 1];
        if (rear.leg != lc.id || rear.branch != 0 ||
            front.leg != lc.id || front.branch != 1) {
            throw std::runtime_error("motor order does not match legs");
        }
        rigs.emplace_back(lc, rear, front);
    }
    return rigs;
}

std::unique_ptr<MotorBus> openBus(const Options& o, const RobotConfig& cfg,
                                  bool suspended) {
    std::unique_ptr<MotorBus> bus;
    if (o.sim) {
        bus = makeSimBus(kSimModel, cfg.loop_hz, o.view, suspended);
        if (!bus) {
            throw std::runtime_error(
                "sim backend not built; use build-sim with MuJoCo");
        }
    } else {
        bus = makeUnitreeBus();
    }
    if (!bus->open(cfg.bus, cfg.motors.data(), cfg.num_motors)) {
        throw std::runtime_error("bus open failed");
    }
    return bus;
}

int runCalib(const RobotConfig& cfg) {
    std::unique_ptr<MotorBus> bus = makeUnitreeBus();
    if (!bus->open(cfg.bus, cfg.motors.data(), cfg.num_motors)) {
        std::fprintf(stderr, "calib: bus open failed\n");
        return 2;
    }

    std::printf("calib: put the dog at CAD q=0, legs unloaded, hold still.\n");
    constexpr int kSamples = 200;
    std::array<MotorCommand, kMaxMotors> cmd{};
    std::array<MotorFeedback, kMaxMotors> fb{};
    std::array<double, kMaxMotors> sum{};
    std::array<double, kMaxMotors> lo{};
    std::array<double, kMaxMotors> hi{};
    lo.fill(1e9);
    hi.fill(-1e9);

    for (int k = 0; k < kSamples; ++k) {
        if (!bus->exchange(cmd.data(), fb.data(), cfg.num_motors)) {
            std::fprintf(stderr, "calib: exchange failed at %d\n", k);
            bus->close();
            return 2;
        }
        for (int i = 0; i < cfg.num_motors; ++i) {
            if (!fb[i].valid || fb[i].mode != 1 || fb[i].error != 0 ||
                !std::isfinite(fb[i].q) || fb[i].temp > cfg.safety.temp_max) {
                std::fprintf(stderr, "calib: bad feedback at motor %d\n", i);
                bus->close();
                return 2;
            }
            sum[i] += fb[i].q;
            lo[i] = std::min(lo[i], static_cast<double>(fb[i].q));
            hi[i] = std::max(hi[i], static_cast<double>(fb[i].q));
        }
    }
    bus->close();

    bool ok = true;
    std::printf("\n// paste into makeConfig() in src/config.cpp:\n");
    for (int i = 0; i < cfg.num_motors; ++i) {
        const double zero = sum[i] / kSamples;
        const double spread = hi[i] - lo[i];
        std::printf("c.motors[%d].zero = %.9f;  // slot=%d id=%d spread=%.6f\n",
                    i, zero, cfg.motors[i].slot, cfg.motors[i].id, spread);
        if (spread > 0.02) {
            std::fprintf(stderr, "calib: motor %d moved too much (%.4f rad)\n",
                         i, spread);
            ok = false;
        }
    }
    std::printf("c.calibrated = true;\n");
    std::printf("\nThen rebuild before air/dog --real.\n");
    return ok ? 0 : 2;
}

using InitFn = std::function<bool(std::vector<LegRig>&)>;
using StepFn = std::function<void(
    double, std::vector<LegRig>&, std::array<MotorCommand, kMaxMotors>&)>;

int runLoop(const Options& o, const RobotConfig& cfg, const char* tag,
            bool suspended, double tau_max, bool init_state,
            InitFn init_fn, StepFn step_fn) {
    if (!o.sim && !cfg.calibrated) {
        std::fprintf(stderr, "%s: robot.calibrated is false; run calib first\n", tag);
        return 2;
    }

    std::unique_ptr<MotorBus> bus = openBus(o, cfg, suspended);
    std::vector<LegRig> rigs = makeRigs(cfg);
    std::array<MotorCommand, kMaxMotors> cmd{};
    std::array<MotorFeedback, kMaxMotors> fb{};

    if (init_state) {
        if (!bus->exchange(cmd.data(), fb.data(), cfg.num_motors)) {
            std::fprintf(stderr, "%s: initial exchange failed\n", tag);
            bus->close();
            return 2;
        }
        for (int i = 0; i < kMaxLegs; ++i) {
            rigs[i].leg.setRef(Vec2::Zero());
            rigs[i].fb = {fb[i * kDofPerLeg], fb[i * kDofPerLeg + 1]};
            if (!rigs[i].leg.update(rigs[i].fb, rigs[i].state)) {
                std::fprintf(stderr, "%s: initial state invalid on leg %d\n", tag, i);
                bus->close();
                return 2;
            }
        }
        if (init_fn && !init_fn(rigs)) {
            bus->close();
            return 2;
        }
    }

    const BusLimits lim{static_cast<float>(cfg.safety.kp_sdk_max),
                        static_cast<float>(cfg.safety.kd_sdk_max),
                        static_cast<float>(tau_max),
                        cfg.safety.temp_max};
    const auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(1.0 / cfg.loop_hz));
    const auto t0 = std::chrono::steady_clock::now();
    auto next = t0;
    uint64_t cycles = 0;
    uint64_t overruns = 0;

    while (true) {
        const double t = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - t0).count();
        if (t >= o.seconds) break;

        step_fn(t, rigs, cmd);

        if (!bus->step(cmd.data(), fb.data(), cfg.num_motors, lim)) {
            std::fprintf(stderr, "%s: bus/feedback fault at cycle %llu\n",
                         tag, static_cast<unsigned long long>(cycles));
            break;
        }
        for (int i = 0; i < kMaxLegs; ++i) {
            rigs[i].fb = {fb[i * kDofPerLeg], fb[i * kDofPerLeg + 1]};
            if (!rigs[i].leg.update(rigs[i].fb, rigs[i].state)) {
                std::fprintf(stderr, "%s: state invalid on leg %d\n", tag, i);
                bus->close();
                return 2;
            }
        }

        ++cycles;
        next += period;
        if (std::chrono::steady_clock::now() > next) ++overruns;
        std::this_thread::sleep_until(next);

        if ((cycles % 200) == 0) {
            const auto& s = rigs[0].state;
            std::printf("%s: cycles=%llu t=%.2f q=(%.3f,%.3f) foot=(%.3f,%.3f)\n",
                        tag, static_cast<unsigned long long>(cycles), t,
                        s.joint.q.x(), s.joint.q.y(), s.foot.x(), s.foot.y());
        }
    }

    bus->close();
    const BusStats st = bus->stats();
    std::printf("%s done: cycles=%llu overruns=%llu errors=%llu\n",
                tag, static_cast<unsigned long long>(cycles),
                static_cast<unsigned long long>(overruns),
                static_cast<unsigned long long>(st.errors));
    return 0;
}

int runAir(const Options& o, const RobotConfig& cfg) {
    auto init = [&](std::vector<LegRig>& rigs) {
        for (int i = 0; i < kMaxLegs; ++i) {
            LegRig& r = rigs[i];
            const Vec2 end = r.state.foot + Vec2(cfg.gait.stride, 0.0);
            if (!r.leg.ik(end, r.q_hold)) {
                std::fprintf(stderr, "air: target unreachable on leg %d\n", i);
                return false;
            }
            if (!r.swing.start(r.state.foot, end, cfg.gait.swing_height,
                               cfg.gait.swing_duration)) {
                std::fprintf(stderr, "air: bad swing on leg %d\n", i);
                return false;
            }
            r.swing_start_s =
                cfg.gait.phase_offset[i] * 2.0 * cfg.gait.swing_duration;
        }
        return true;
    };

    auto step = [&](double t, std::vector<LegRig>& rigs,
                    std::array<MotorCommand, kMaxMotors>& cmd) {
        for (int i = 0; i < kMaxLegs; ++i) {
            LegRig& r = rigs[i];
            Vec2 q = Vec2::Zero();
            const double dt = t - r.swing_start_s;
            if (dt >= 0.0 && dt < cfg.gait.swing_duration) {
                Vec2 foot, vel, qi;
                if (r.swing.sample(dt, foot, vel) && r.leg.ik(foot, qi)) {
                    q = r.leg.clampJoint(qi);
                }
            } else if (dt >= cfg.gait.swing_duration) {
                q = r.leg.clampJoint(r.q_hold);
            }

            r.controller.jointPos(q, r.joint);
            r.leg.toMotor(r.joint, r.cmd);
            r.controller.applyFirmwareGains(r.cmd);
            cmd[i * kDofPerLeg] = r.cmd[0];
            cmd[i * kDofPerLeg + 1] = r.cmd[1];
        }
    };

    return runLoop(o, cfg, "air", true, cfg.safety.tau_air_max_rotor,
                   true, init, step);
}

int runDog(const Options& o, const RobotConfig& cfg) {
    std::printf("dog: damping only; stand/trot/VMC not implemented yet.\n");

    auto step = [&](double, std::vector<LegRig>&,
                    std::array<MotorCommand, kMaxMotors>& cmd) {
        for (int i = 0; i < kMaxMotors; ++i) {
            cmd[i] = MotorCommand{};
            cmd[i].kd = static_cast<float>(cfg.motors[i].kd_sdk);
        }
    };

    return runLoop(o, cfg, "dog", false, cfg.safety.tau_dog_max_rotor,
                   false, nullptr, step);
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
        if (o.mode == Mode::Air) return runAir(o, cfg);
        return runDog(o, cfg);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "quadruped: %s\n", e.what());
        return 2;
    }
}
