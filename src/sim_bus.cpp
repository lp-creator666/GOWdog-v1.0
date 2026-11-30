#include "bus.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <string>


#if defined(QUADRUPED_WITH_SIM)
#include <mujoco/mujoco.h>
#if defined(QUADRUPED_WITH_GLFW)
#include <GLFW/glfw3.h>
#endif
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
    SimBus(std::string model_path, double loop_hz, bool view, bool suspended,
           double base_z)
        : model_path_(std::move(model_path)),
          loop_hz_(loop_hz),
          view_(view),
          suspended_(suspended),
          base_z_(base_z) {}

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

        // air：base 由 suspension_weld 固定；dog：释放 weld，base 自由下落。
        const int weld = mj_name2id(model_, mjOBJ_EQUALITY, "suspension_weld");
        if (weld < 0) {
            std::fprintf(stderr, "[sim] equality 'suspension_weld' not found\n");
            close();
            return false;
        }
        std::printf("[sim] suspension_weld=%s\n", suspended_ ? "active" : "released");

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
        data_->eq_active[weld] = suspended_ ? 1 : 0;
        if (!suspended_) {
            data_->qpos[2] = base_z_;
        }
        mj_forward(model_, data_);
        std::printf("[sim] base_z=%.4f m\n", data_->qpos[2]);

        // 200 Hz 控制 / 1 ms 仿真 = 5 个子步；子步内重算 PD。
        substeps_ = 1;
        if (std::isfinite(loop_hz_) && loop_hz_ > 0.0 &&
            model_->opt.timestep > 0.0) {
            const double steps = 1.0 / (loop_hz_ * model_->opt.timestep);
            substeps_ = std::max(1, static_cast<int>(std::lround(steps)));
        }

        if (view_ && !initViewer()) {
            close();
            return false;
        }
        return true;
    }

    void close() override {
        closeViewer();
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

        // 先整体检查命令，避免部分电机已经动、部分没动。
        for (int i = 0; i < n; ++i) {
            const MotorCommand& m = cmd[i];
            if (!std::isfinite(m.q) || !std::isfinite(m.dq) ||
                !std::isfinite(m.tau) || !std::isfinite(m.kp) ||
                !std::isfinite(m.kd)) {
                for (int j = 0; j < n; ++j) data_->ctrl[act_[j]] = 0.0;
                for (int j = 0; j < n; ++j) {
                    fb[j] = MotorFeedback{};
                    fb[j].id = static_cast<uint8_t>(cfg_[j].id);
                }
                stats_.errors++;
                stats_.exchanges++;
                finishTiming(start);
                return false;
            }
        }

        // 每个 1 ms 物理子步都重新读 q/dq、重新算固件 PD；不是 5 ms 一次常值力矩。
        for (int s = 0; s < substeps_; ++s) {
            for (int i = 0; i < n; ++i) {
                const MotorConfig& c = cfg_[i];
                const MotorCommand& m = cmd[i];
                const int act = act_[i];

                const double q_joint = data_->qpos[qpos_adr_[i]];
                const double dq_joint = data_->qvel[dof_adr_[i]];
                const double q_rotor = c.zero + c.sign * c.gear * q_joint;
                const double dq_rotor = c.sign * c.gear * dq_joint;

                const double tau_rotor =
                    static_cast<double>(m.tau) +
                    static_cast<double>(m.kp) *
                        (static_cast<double>(m.q) - q_rotor) +
                    static_cast<double>(m.kd) *
                        (static_cast<double>(m.dq) - dq_rotor);

                double tau_joint = c.sign * c.gear * tau_rotor;
                if (model_->actuator_ctrllimited[act] != 0) {
                    tau_joint = clampToRange(
                        tau_joint,
                        model_->actuator_ctrlrange[2 * act],
                        model_->actuator_ctrlrange[2 * act + 1]);
                }
                data_->ctrl[act] = tau_joint;
            }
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

        renderViewer();
        stats_.exchanges++;
        finishTiming(start);
        return true;
    }

    BusStats stats() const override { return stats_; }

    bool baseState(BaseState& out) const override {
        if (data_ == nullptr) return false;

        // MuJoCo 四元数顺序 [w, x, y, z]。
        const double qw = data_->qpos[3];
        const double qx = data_->qpos[4];
        const double qy = data_->qpos[5];
        const double qz = data_->qpos[6];

        const double yaw = std::atan2(
            2.0 * (qw * qz + qx * qy),
            1.0 - 2.0 * (qy * qy + qz * qz));

        const double vx_world = data_->qvel[0];
        const double vy_world = data_->qvel[1];

        out.yaw = yaw;
        out.vel_body.x() =  std::cos(yaw) * vx_world + std::sin(yaw) * vy_world;
        out.vel_body.y() = -std::sin(yaw) * vx_world + std::cos(yaw) * vy_world;
        out.valid = true;
        return true;
    }

private:
#if defined(QUADRUPED_WITH_GLFW)
    static void cursorCallback(GLFWwindow* window, double x, double y) {
        auto* self = static_cast<SimBus*>(glfwGetWindowUserPointer(window));
        if (self == nullptr) return;
        if (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS) {
            if (self->mouse_valid_) {
                self->cam_.azimuth -= (x - self->mouse_x_) * 0.30;
                self->cam_.elevation += (y - self->mouse_y_) * 0.30;
                self->cam_.elevation =
                    std::max(-89.0, std::min(89.0, self->cam_.elevation));
            }
            self->mouse_x_ = x;
            self->mouse_y_ = y;
            self->mouse_valid_ = true;
        } else {
            self->mouse_valid_ = false;
        }
    }

    static void scrollCallback(GLFWwindow* window, double /*dx*/, double dy) {
        auto* self = static_cast<SimBus*>(glfwGetWindowUserPointer(window));
        if (self == nullptr) return;
        self->cam_.distance *= std::exp(-dy * 0.10);
        self->cam_.distance =
            std::max(0.20, std::min(10.0, self->cam_.distance));
    }

    bool initViewer() {
        if (!glfwInit()) {
            std::fprintf(stderr, "[sim] glfwInit failed (no display?)\n");
            return false;
        }
        glfw_initialized_ = true;
        glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
        glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
        glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_COMPAT_PROFILE);
        window_ = glfwCreateWindow(1280, 960, "quadruped sim", nullptr, nullptr);
        if (window_ == nullptr) {
            std::fprintf(stderr, "[sim] glfwCreateWindow failed\n");
            closeViewer();
            return false;
        }
        glfwMakeContextCurrent(window_);
        glfwSwapInterval(0);
        glfwSetWindowUserPointer(window_, this);
        glfwSetCursorPosCallback(window_, &SimBus::cursorCallback);
        glfwSetScrollCallback(window_, &SimBus::scrollCallback);

        mjv_defaultCamera(&cam_);
        mjv_defaultOption(&opt_);
        mjv_defaultScene(&scn_);
        mjv_makeScene(model_, &scn_, 2000);
        scene_made_ = true;
        mjr_defaultContext(&con_);
        mjr_makeContext(model_, &con_, mjFONTSCALE_150);
        context_made_ = true;
        mjr_setBuffer(mjFB_WINDOW, &con_);

        cam_.lookat[0] = 0.0;
        cam_.lookat[1] = 0.0;
        cam_.lookat[2] = 0.30;
        cam_.distance = 1.8;
        cam_.azimuth = 135.0;
        cam_.elevation = -24.0;
        std::printf("[sim] viewer: drag left mouse=rotate, wheel=zoom\n");
        return true;
    }

    void closeViewer() {
        if (window_ != nullptr) {
            glfwMakeContextCurrent(window_);
            if (context_made_) {
                mjr_freeContext(&con_);
                context_made_ = false;
            }
            if (scene_made_) {
                mjv_freeScene(&scn_);
                scene_made_ = false;
            }
            glfwDestroyWindow(window_);
            window_ = nullptr;
        }
        if (glfw_initialized_) {
            glfwTerminate();
            glfw_initialized_ = false;
        }
        mouse_valid_ = false;
    }

    void renderViewer() {
        if (window_ == nullptr) return;
        if (glfwWindowShouldClose(window_) != 0) {
            closeViewer();
            return;
        }
        glfwMakeContextCurrent(window_);
        int width = 0;
        int height = 0;
        glfwGetFramebufferSize(window_, &width, &height);
        if (width <= 0 || height <= 0) return;
        mjv_updateScene(model_, data_, &opt_, nullptr, &cam_, mjCAT_ALL, &scn_);
        mjrRect viewport{0, 0, width, height};
        mjr_render(viewport, &scn_, &con_);
        glfwSwapBuffers(window_);
        glfwPollEvents();
    }
#else
    bool initViewer() {
        std::fprintf(stderr,
                     "[sim] this build has no GLFW; rebuild with GLFW to use --view\n");
        return false;
    }
    void closeViewer() {}
    void renderViewer() {}
#endif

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
    bool view_ = false;
    bool suspended_ = true;
    double base_z_ = 0.0;
    mjModel* model_ = nullptr;
    mjData* data_ = nullptr;
    int n_ = 0;
    int substeps_ = 1;

    std::array<MotorConfig, kMaxMotors> cfg_{};
    std::array<int, kMaxMotors> act_{};
    std::array<int, kMaxMotors> qpos_adr_{};
    std::array<int, kMaxMotors> dof_adr_{};
    BusStats stats_{};

#if defined(QUADRUPED_WITH_GLFW)
    GLFWwindow* window_ = nullptr;
    bool glfw_initialized_ = false;
    bool scene_made_ = false;
    bool context_made_ = false;
    mjvCamera cam_{};
    mjvOption opt_{};
    mjvScene scn_{};
    mjrContext con_{};
    double mouse_x_ = 0.0;
    double mouse_y_ = 0.0;
    bool mouse_valid_ = false;
#endif
};

#endif // QUADRUPED_WITH_SIM

std::unique_ptr<MotorBus> makeSimBus(const std::string& model_path,
                                     double loop_hz, bool view,
                                     bool suspended, double base_z) {
#if defined(QUADRUPED_WITH_SIM)
    return std::make_unique<SimBus>(model_path, loop_hz, view, suspended, base_z);
#else
    (void)model_path;
    (void)loop_hz;
    (void)view;
    (void)suspended;
    (void)base_z;
    return nullptr;
#endif
}

} // namespace quadruped
