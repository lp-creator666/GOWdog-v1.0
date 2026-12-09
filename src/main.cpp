#include "bus.hpp"
#include "config.hpp"
#include "controller.hpp"
#include "imu.hpp"
#include "kinematics.hpp"
#include "planner.hpp"
#include "state_estimator.hpp"
#if defined(QUADRUPED_WITH_OSQP)
#include "mpc_stand.hpp"
#include "mpc_trot.hpp"
#endif

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <optional>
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
    bool mpcStand = false;
    bool mpcTrotShadow = false;
    bool mpcTrot = false;
    bool stateShadow = false;
    bool estimatedState = false;
    bool estimatedHeight = false;
    std::optional<double> simSpeed;
    double seconds = 6.0;
};

void usage() {
    std::printf(
        "usage:\n"
        "  quadruped calib\n"
        "  quadruped dog --real [--seconds S]\n"
        "  quadruped dog --sim [--view] [--seconds S] [--state-shadow] [--sim-speed MPS] [--mpc-trot-shadow|--mpc-trot]\n"
        "  quadruped dog --sim --mpc-trot --estimated-state [--estimated-height] [--view] [--seconds S] [--sim-speed MPS]\n"
        "  quadruped dog --sim --mpc-stand [--view] [--seconds S] [--state-shadow]\n");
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
        else if (a == "--mpc-stand") o.mpcStand = true;
        else if (a == "--mpc-trot-shadow") o.mpcTrotShadow = true;
        else if (a == "--mpc-trot") o.mpcTrot = true;
        else if (a == "--state-shadow") o.stateShadow = true;
        else if (a == "--estimated-state") o.estimatedState = true;
        else if (a == "--estimated-height") o.estimatedHeight = true;
        else if (a == "--sim-speed") {
            if (++i >= argc) throw std::runtime_error("--sim-speed needs a speed in m/s");
            const double speed = std::stod(argv[i]);
            if (!std::isfinite(speed) || speed <= 0.0)
                throw std::runtime_error("--sim-speed must be > 0");
            o.simSpeed = speed;
        }
        else if (a == "--seconds") {
            if (++i >= argc) throw std::runtime_error("--seconds needs a number");
            o.seconds = std::stod(argv[i]);
            if (!std::isfinite(o.seconds) || o.seconds <= 0.0)
                throw std::runtime_error("--seconds must be > 0");
        } else throw std::runtime_error("unknown option: " + a);
    }

    if (o.view && !o.sim) throw std::runtime_error("--view requires --sim");
    if (o.stateShadow && (o.mode != Mode::Dog || !o.sim || o.real))
        throw std::runtime_error("--state-shadow requires dog --sim");
    if (o.estimatedState && (!o.mpcTrot || !o.sim || o.real || o.mode != Mode::Dog))
        throw std::runtime_error("--estimated-state requires dog --sim --mpc-trot");
    if (o.estimatedHeight && !o.estimatedState)
        throw std::runtime_error("--estimated-height requires --estimated-state");
    if (o.simSpeed && (o.mode != Mode::Dog || !o.sim || o.mpcStand))
        throw std::runtime_error("--sim-speed requires dog --sim in a trot mode");
    const int mpcModes = o.mpcStand + o.mpcTrotShadow + o.mpcTrot;
    if (mpcModes > 0 && (o.mode != Mode::Dog || !o.sim || o.real))
        throw std::runtime_error("MPC modes require dog --sim");
    if (mpcModes > 1)
        throw std::runtime_error("choose one MPC mode");
#if !defined(QUADRUPED_WITH_OSQP)
    if (mpcModes > 0)
        throw std::runtime_error("MPC modes require -DQUADRUPED_BUILD_MPC_SOLVER=ON and OSQP 1.x");
#endif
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

double gaitPhase(double time, const GaitConfig& gait, int leg, double phase0) {
    const double phase = std::fmod((time - kStandTime) / gait.period + gait.phase_offset[leg] + phase0, 1.0);
    return phase < 0.0 ? phase + 1.0 : phase;
}

double stanceWeight(double phase, double duty, double overlap) {
    return 0.5 * std::min({phase, duty - phase, overlap}) / overlap;
}

#if defined(QUADRUPED_WITH_OSQP)
bool useEstimatedMotion(StandObservation& observation, const std::optional<StateEstimate>& estimate,
                        const ImuSample& imu, bool useHeight) {
    constexpr uint64_t kMaxEstimateAgeUs = 5000;
    if (!estimate || !imu.valid || imu.stamp_us != estimate->stampUs ||
        estimate->stampUs > observation.stampUs || observation.stampUs - estimate->stampUs > kMaxEstimateAgeUs ||
        (useHeight && !estimate->heightValid))
        return false;

    // IMU 通常比控制拍早一个物理子步，用本帧角速度和加速度推进到控制时刻。
    const double dt = (observation.stampUs - estimate->stampUs) * 1e-6;
    const double rate = imu.omega_body.norm();
    Quat attitude = estimate->bodyToWorld;
    if (rate > 0.0) attitude = (attitude * Quat(Eigen::AngleAxisd(dt * rate, imu.omega_body / rate))).normalized();
    const Vec3 acceleration = estimate->bodyToWorld * imu.acc_body + Vec3(0.0, 0.0, -kGravity);
    const Vec3 velocity = estimate->comVelocity + dt * acceleration;
    if (!attitude.coeffs().allFinite() || !velocity.allFinite()) return false;

    if (useHeight) {
        const double height = estimate->com.z() + dt * (estimate->comVelocity.z() + 0.5 * dt * acceleration.z());
        if (!std::isfinite(height)) return false;
        observation.com.z() = height;
    }
    observation.bodyToWorld = attitude;
    observation.angularVelocity = attitude * imu.omega_body;
    observation.comVelocity = velocity;
    return true;
}
#endif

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

    std::optional<StateEstimator> estimator;
    std::optional<StateEstimate> latestEstimate;
    StateShadowComparison stateComparison;
    if (o.stateShadow || o.estimatedState) {
        StateEstimatorModel model;
        if (!bus->configureStateShadow(model)) throw std::runtime_error("dog: state shadow model unavailable");
        estimator.emplace(cfg, model);
    }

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
    bus->baseState(base);
    const Vec2 startPosition = base.pos_world;
    const auto simStart = bus->simulationStampUs();
    auto simStamp = simStart;
    const auto simElapsed = [&] { return (simStamp - simStart) / 1e6; };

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

#if defined(QUADRUPED_WITH_OSQP)
    mpc::StandController mpcStand(cfg.mass);
    std::optional<mpc::TrotShadowWorker> trotShadow;
    if (o.mpcTrotShadow || o.mpcTrot) trotShadow.emplace(cfg);
    mpc::TrotHandoff trotHandoff;
    const auto shadowTicks = static_cast<uint64_t>(std::max(1L, std::lround(mpc::TrotShadow::kDt * cfg.loop_hz)));
    StandObservation observation;
    uint64_t estimateRejected = 0;
    std::array<Vec2, kMaxLegs> mpcTorque;
#endif

    const double T_swing = cfg.gait.period * (1.0 - cfg.gait.duty);
    // 重叠相占空比：duty > 0.5 时，前后两个半周期都有一段四脚着地。
    const double overlap = cfg.gait.duty - 0.5;
    // 从重叠相中点起步，起始四条腿的权重都是 0.25，避免站立到步态的第一拍跳变。
    const double phase0 = 0.5 * overlap;
    if (o.mpcStand) std::puts("dog: MPC stand, MuJoCo synchronized state");
    else if (o.estimatedState) std::puts("dog: MPC support and local VMC swing, estimated attitude and velocity");
    else if (o.mpcTrot) std::puts("dog: MPC support and local VMC swing, MuJoCo synchronized state");
    else std::puts("dog: overlap Trot, local VMC, stance-leg speed for foot placement");

    while (true) {
        // 仿真中的步态相位和运行时长随物理步推进。
        const double t = o.sim ? simElapsed() : std::chrono::duration<double>(
            std::chrono::steady_clock::now() - t0).count();
        if (t >= o.seconds) break;

        const bool trot = !o.mpcStand && t >= kStandTime;
#if defined(QUADRUPED_WITH_OSQP)
        bool useMpc = false;
        if (o.mpcStand) {
            if (!bus->standObservation(observation))
                throw std::runtime_error("dog: MPC stand observation unavailable");
            std::array<Mat2, kMaxLegs> jacobians;
            bool jacobiansValid = true;
            for (int i = 0; i < kMaxLegs; ++i) {
                jacobians[i] = rigs[i].state.J;
                jacobiansValid &= rigs[i].state.jac_valid;
            }
            useMpc = mpcStand.step(observation, jacobians, jacobiansValid, mpcTorque);
        }
#endif
        std::array<bool, kMaxLegs> stance{};
        std::array<double, kMaxLegs> phase{};
        std::array<double, kMaxLegs> weights{};
        double weighted_speed = 0.0;
        double speed_weight = 0.0;
        for (int i = 0; i < kMaxLegs; ++i) {
            if (trot) {
                const double p = gaitPhase(t, cfg.gait, i, phase0);
                phase[i] = p;
                stance[i] = p < cfg.gait.duty;
                if (stance[i]) {
                    // 支撑相首尾线性换载，两组对角腿的权重互补。
                    weights[i] = stanceWeight(p, cfg.gait.duty, overlap);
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

#if defined(QUADRUPED_WITH_OSQP)
        std::optional<mpc::TrotCommand> trotCommand;
        bool trotObsValid = false;
        if (trotShadow && trot) {
            trotObsValid = bus->standObservation(observation) && observation.stampUs == simStamp;
            if (trotObsValid && o.estimatedState) {
                trotObsValid = useEstimatedMotion(observation, latestEstimate, imu, o.estimatedHeight);
                if (!trotObsValid) ++estimateRejected;
            }
            std::array<Mat2, kMaxLegs> jacobians;
            unsigned planned = 0, validJacobians = 0;
            for (int i = 0; i < kMaxLegs; ++i) {
                jacobians[i] = rigs[i].state.J;
                if (stance[i]) planned |= 1u << i;
                if (rigs[i].state.jac_valid) validJacobians |= 1u << i;
            }
            trotCommand = trotHandoff.update(trotShadow->latestPlan(), trotObsValid ? &observation : nullptr,
                                             planned, jacobians, validJacobians);
        }
#endif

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
#if defined(QUADRUPED_WITH_OSQP)
            if (useMpc) joint.tau_ff = mpcTorque[i];
            else
#endif
            {
                r.controller.footImpedance(
                    r.state, p_des, v_des,
                    Vec2(0.0, -cfg.mass * kGravity * weight), kp, kd, joint);
            }
#if defined(QUADRUPED_WITH_OSQP)
            const bool useTrotMpc = o.mpcTrot && trotCommand && ((trotCommand->support >> i) & 1u);
            if (useTrotMpc) {
                constexpr double limit = mpc::TrotHandoff::kTorqueLimit;
                const Vec2 vmc = joint.tau_ff.cwiseMax(-limit).cwiseMin(limit);
                joint.tau_ff = (1.0 - trotCommand->blend) * vmc + trotCommand->blend * trotCommand->torque[i];
            }
#else
            constexpr bool useTrotMpc = false;
#endif
            r.leg.toMotor(joint, leg_cmd);

            const float kd_sdk = static_cast<float>(o.mpcStand || useTrotMpc ? 0.0 : cfg.vmc.kd_sdk);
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

#if defined(QUADRUPED_WITH_OSQP)
        if (trotShadow && trot && cycles % shadowTicks == 0) {
            std::array<mpc::TrotFootPreview, kMaxLegs> preview;
            bool valid = trotObsValid;
            for (int i = 0; valid && i < kMaxLegs; ++i) {
                const auto& rig = rigs[i];
                const auto& legConfig = cfg.legs[i];
                const Vec2 target = rig.swing_prev ? rig.swing_target :
                    raibertTarget(rig, legConfig, forward_speed, cfg);
                const Vec2 foot = legConfig.hip_xz + target;
                Vec2 q;
                preview[i].phase = phase[i];
                preview[i].landingOffsetBody = Vec3(foot.x(), legConfig.foot_y, foot.y());
                preview[i].currentJ = rig.state.J;
                valid = rig.state.jac_valid && rig.leg.ik(target, q) &&
                        rig.leg.jacobian(q, preview[i].landingJ);
            }
            if (valid) trotShadow->submit(observation, preview);
            else trotShadow->skip();
        }
#endif
        if (!bus->step(cmd.data(), fb.data(), cfg.num_motors, lim))
            throw std::runtime_error("dog: bus or feedback fault");
        if (o.sim) {
            const auto stamp = bus->simulationStampUs();
            if (stamp <= simStamp) throw std::runtime_error("dog: simulation clock did not advance");
            simStamp = stamp;
        }
        updateLegs(rigs, fb, false);
        JointSample joints_at_imu;
        const bool imu_sync_ok = imu_source && imu_source->latest(imu) &&
                                 bus->jointSampleAt(imu.stamp_us, joints_at_imu);
        if (estimator && simElapsed() > 0.5) {
            const bool compare = simElapsed() > 1.5;
            if (imu_sync_ok) {
                const double imuTime = (imu.stamp_us - simStart) * 1e-6;
                const bool imuTrot = !o.mpcStand && imuTime >= kStandTime;
                unsigned planned = 0;
                std::array<double, kMaxLegs> estimateWeights{};
                for (int i = 0; i < kMaxLegs; ++i) {
                    const double p = imuTrot ? gaitPhase(imuTime, cfg.gait, i, phase0) : 0.0;
                    if (p >= cfg.gait.duty) continue;
                    planned |= 1u << i;
                    estimateWeights[i] = imuTrot ? stanceWeight(p, cfg.gait.duty, overlap) : 0.25;
                }
                latestEstimate = estimator->update(imu, joints_at_imu, planned, estimateWeights);
                StateEstimatorTruth truth;
                if (compare) {
                    if (latestEstimate && bus->stateShadowTruth(truth)) stateComparison.record(*latestEstimate, truth, planned);
                    else stateComparison.skip();
                }
            } else {
                latestEstimate.reset();
                if (compare) stateComparison.skip();
            }
        }
        if (!bus->baseState(base)) base = BaseState{};

        ++cycles;
        next += period;
        if (std::chrono::steady_clock::now() > next) ++overruns;
        std::this_thread::sleep_until(next);

        if ((cycles % 200) == 0) {
            if (estimator && stateComparison.hasSamples()) stateComparison.print();
#if defined(QUADRUPED_WITH_OSQP)
            if (trotShadow) {
                trotShadow->print();
                trotHandoff.print(o.mpcTrot);
            }
            if (o.mpcStand) {
                const Eigen::Matrix3d R = observation.bodyToWorld.toRotationMatrix();
                const double pitch = std::asin(std::clamp(-R(2, 0), -1.0, 1.0));
                const double roll = std::atan2(R(2, 1), R(2, 2));
                const auto& f = observation.normalForce;
                std::printf("mpc stand: sim_t=%.3f active=%d x=%.4f z=%.4f vx=%.4f vz=%.4f "
                            "pitch=%.4f roll=%.4f fz=(%.2f,%.2f,%.2f,%.2f) tau_joint=%.3f\n",
                            observation.stampUs * 1e-6, useMpc ? 1 : 0, observation.com.x(),
                            observation.com.z(), observation.comVelocity.x(), observation.comVelocity.z(),
                            pitch, roll, f[0], f[1], f[2], f[3], observation.appliedTorqueMax);
            }
#endif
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
    if (o.sim) {
        const double wallTime = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        const Vec2 distance = base.pos_world - startPosition;
        std::printf("sim done: sim_t=%.3f s wall_t=%.3f s dx=%.3f m dy=%.3f m\n",
                    simElapsed(), wallTime, distance.x(), distance.y());
    }
    if (estimator) {
        stateComparison.print();
        if (o.seconds > 1.5 && !stateComparison.hasSamples())
            throw std::runtime_error("dog: no aligned state shadow samples");
    }
#if defined(QUADRUPED_WITH_OSQP)
    if (o.estimatedState)
        std::printf("mpc trot state: estimate_rejected=%llu\n", static_cast<unsigned long long>(estimateRejected));
    if (trotShadow) {
        const bool solved = trotShadow->finish();
        trotHandoff.print(o.mpcTrot);
        if (!solved) throw std::runtime_error("dog: MPC trot produced no solution");
        if (o.mpcTrot && !trotHandoff.hasAccepted())
            throw std::runtime_error("dog: MPC trot never took control");
    }
    if (o.mpcStand) {
        const auto& ms = mpcStand.stats();
        std::printf("mpc stand done: active=%llu fallback=%llu solves=%llu failures=%llu max_solve_ms=%.3f\n",
                    static_cast<unsigned long long>(ms.activeCycles),
                    static_cast<unsigned long long>(ms.fallbackCycles),
                    static_cast<unsigned long long>(ms.solves),
                    static_cast<unsigned long long>(ms.solveFailures), ms.maxSolveMs);
        if (ms.activeCycles == 0) throw std::runtime_error("dog: MPC stand never took control");
        if (observation.bodyToWorld.toRotationMatrix()(2, 2) < 0.8)
            throw std::runtime_error("dog: MPC stand ended outside the standing attitude range");
    }
#endif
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
        if (o.simSpeed) cfg.vmc.v_ref = *o.simSpeed;
        if (o.mode == Mode::Calib) return runCalib(cfg);
        return runDog(o, cfg);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "quadruped: %s\n", e.what());
        return 2;
    }
}
