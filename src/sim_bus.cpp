#include "hardware_io.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <string>

#include "logger.hpp"

#if defined(QUADRUPED_WITH_SIM)
#include <mujoco/mujoco.h>
#endif

namespace quadruped {

#if defined(QUADRUPED_WITH_SIM)

namespace {

constexpr const char* kLegNames[] = {"FL", "FR", "RL", "RR"};

double clampToRange(double value, double lo, double hi) {
    if (lo > hi) {
        return 0.0;
    }
    return std::max(lo, std::min(value, hi));
}

} // namespace

// 仿真电机总线：接口仍然是转子侧 MotorCommand/MotorFeedback。
// 内部把转子侧 PD 换成关节力矩写进 MuJoCo ctrl，再把关节状态换回转子侧。
class SimBus final : public MotorBus {
public:
    SimBus(std::string model_path, double loop_hz)
        : model_path_(std::move(model_path)), loop_hz_(loop_hz) {}

    ~SimBus() override { close(); }

    bool open(const BusConfig& bus, const MotorConfig* motors, int n) override {
        (void)bus;
        close();
        stats_ = BusStats{};

        if (motors == nullptr || n <= 0 || n > kMaxMotors) {
            std::fprintf(stderr, "[sim] open: invalid motor count %d\n", n);
            return false;
        }
        if (model_path_.empty()) {
            std::fprintf(stderr, "[sim] open: empty model path\n");
            return false;
        }

        char error[1000] = {};
        model_ = mj_loadXML(model_path_.c_str(), nullptr, error, sizeof(error));
        if (model_ == nullptr) {
            std::fprintf(stderr, "[sim] mj_loadXML(%s) failed: %s\n",
                         model_path_.c_str(), error);
            return false;
        }

        data_ = mj_makeData(model_);
        if (data_ == nullptr) {
            std::fprintf(stderr, "[sim] mj_makeData failed\n");
            close();
            return false;
        }

        for (int i = 0; i < n; ++i) {
            const MotorConfig& m = motors[i];
            if (m.branch != 0 && m.branch != 1) {
                std::fprintf(stderr, "[sim] slot %d: invalid branch %d\n",
                             m.slot, m.branch);
                close();
                return false;
            }

            const int leg = static_cast<int>(m.leg);
            if (leg < 0 || leg >= 4) {
                std::fprintf(stderr, "[sim] slot %d: invalid leg\n", m.slot);
                close();
                return false;
            }

            char actuator_name[32] = {};
            std::snprintf(actuator_name, sizeof(actuator_name), "%s_M%d_tau",
                          kLegNames[leg], m.branch + 1);

            const int act = mj_name2id(model_, mjOBJ_ACTUATOR, actuator_name);
            if (act < 0) {
                std::fprintf(stderr, "[sim] actuator '%s' not found\n",
                             actuator_name);
                close();
                return false;
            }
            if (model_->actuator_trntype[act] != mjTRN_JOINT) {
                std::fprintf(stderr, "[sim] actuator '%s' is not joint-driven\n",
                             actuator_name);
                close();
                return false;
            }

            const int joint = model_->actuator_trnid[2 * act];
            if (joint < 0) {
                std::fprintf(stderr, "[sim] actuator '%s' has no joint\n",
                             actuator_name);
                close();
                return false;
            }

            cfg_[i] = m;
            act_[i] = act;
            qpos_adr_[i] = model_->jnt_qposadr[joint];
            dof_adr_[i] = model_->jnt_dofadr[joint];
            std::printf("[sim] slot=%d leg=%s branch=%d actuator=%s joint=%s\n",
                        m.slot, kLegNames[leg], m.branch, actuator_name,
                        mj_id2name(model_, mjOBJ_JOINT, joint));
        }

        n_ = n;
        if (model_->nkey > 0) {
            mj_resetDataKeyframe(model_, data_, 0);
        } else {
            mj_resetData(model_, data_);
        }
        mj_forward(model_, data_);

        // 200 Hz 控制 / 2 ms 仿真，一次 exchange 约 2.5 个子步；取整到 3。
        // 这是“逻辑能跑”的近似，不追求仿真时间与真实时间完全一致。
        substeps_ = 1;
        if (std::isfinite(loop_hz_) && loop_hz_ > 0.0 &&
            model_->opt.timestep > 0.0) {
            const double steps = 1.0 / (loop_hz_ * model_->opt.timestep);
            substeps_ = std::max(1, static_cast<int>(std::lround(steps)));
        }

        return true;
    }

    void close() override {
        if (data_ != nullptr) {
            mj_deleteData(data_);
            data_ = nullptr;
        }
        if (model_ != nullptr) {
            mj_deleteModel(model_);
            model_ = nullptr;
        }
        n_ = 0;
        substeps_ = 1;
        act_.fill(-1);
        qpos_adr_.fill(-1);
        dof_adr_.fill(-1);
    }

    bool exchange(const MotorCommand* cmd, MotorFeedback* fb, int n) override {
        const auto start = std::chrono::steady_clock::now();
        if (model_ == nullptr || data_ == nullptr || cmd == nullptr ||
            fb == nullptr || n != n_ || n <= 0) {
            stats_.errors++;
            return false;
        }

        bool ok = true;
        for (int i = 0; i < n; ++i) {
            const MotorConfig& c = cfg_[i];
            const MotorCommand& m = cmd[i];

            if (!std::isfinite(m.q) || !std::isfinite(m.dq) ||
                !std::isfinite(m.tau) || !std::isfinite(m.kp) ||
                !std::isfinite(m.kd)) {
                data_->ctrl[act_[i]] = 0.0;
                fb[i] = MotorFeedback{};
                fb[i].id = static_cast<uint8_t>(c.id);
                stats_.errors++;
                ok = false;
                continue;
            }

            const double q_joint = data_->qpos[qpos_adr_[i]];
            const double dq_joint = data_->qvel[dof_adr_[i]];

            const double q_rotor = c.zero + c.sign * c.gear * q_joint;
            const double dq_rotor = c.sign * c.gear * dq_joint;

            const double tau_rotor =
                static_cast<double>(m.tau) +
                static_cast<double>(m.kp) * (static_cast<double>(m.q) - q_rotor) +
                static_cast<double>(m.kd) * (static_cast<double>(m.dq) - dq_rotor);

            double tau_joint = c.sign * c.gear * tau_rotor;
            const int act = act_[i];
            if (model_->actuator_ctrllimited[act] != 0) {
                tau_joint = clampToRange(
                    tau_joint,
                    model_->actuator_ctrlrange[2 * act],
                    model_->actuator_ctrlrange[2 * act + 1]);
            }
            data_->ctrl[act] = tau_joint;
        }

        if (!ok) {
            stats_.exchanges++;
            finishTiming(start);
            return false;
        }

        for (int s = 0; s < substeps_; ++s) {
            mj_step(model_, data_);
        }

        for (int i = 0; i < n; ++i) {
            const MotorConfig& c = cfg_[i];
            const int act = act_[i];

            const double q_joint = data_->qpos[qpos_adr_[i]];
            const double dq_joint = data_->qvel[dof_adr_[i]];
            const double gear = model_->actuator_gear[6 * act];
            const double tau_joint = data_->actuator_force[act] * gear;

            fb[i] = MotorFeedback{};
            fb[i].q = static_cast<float>(c.zero + c.sign * c.gear * q_joint);
            fb[i].dq = static_cast<float>(c.sign * c.gear * dq_joint);
            fb[i].tau = static_cast<float>(c.sign * tau_joint / c.gear);
            fb[i].temp = 25;
            fb[i].id = static_cast<uint8_t>(c.id);
            fb[i].mode = 1;  // FOC
            fb[i].error = 0;
            fb[i].valid = true;
            fb[i].stamp_ns = nowNs();
        }

        stats_.exchanges++;
        finishTiming(start);
        return true;
    }

    BusStats stats() const override { return stats_; }

private:
    void finishTiming(std::chrono::steady_clock::time_point start) {
        const auto elapsed = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now() - start);
        const auto us = static_cast<uint32_t>(
            std::min<int64_t>(elapsed.count(),
                              std::numeric_limits<uint32_t>::max()));
        stats_.last_exchange_us = us;
        stats_.max_exchange_us = std::max(stats_.max_exchange_us, us);
    }

    std::string model_path_;
    double loop_hz_ = 0.0;
    mjModel* model_ = nullptr;
    mjData* data_ = nullptr;
    int n_ = 0;
    int substeps_ = 1;

    std::array<MotorConfig, kMaxMotors> cfg_{};
    std::array<int, kMaxMotors> act_{};
    std::array<int, kMaxMotors> qpos_adr_{};
    std::array<int, kMaxMotors> dof_adr_{};
    BusStats stats_{};
};

#endif // QUADRUPED_WITH_SIM

std::unique_ptr<MotorBus> makeSimBus(const std::string& model_path,
                                     double loop_hz) {
#if defined(QUADRUPED_WITH_SIM)
    return std::make_unique<SimBus>(model_path, loop_hz);
#else
    (void)model_path;
    (void)loop_hz;
    return nullptr;
#endif
}

} // namespace quadruped
