#include "bus.hpp"
#include "imu.hpp"
#include "state_estimator.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>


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

uint64_t simStampUs(double time) {
    return static_cast<uint64_t>(std::llround(time * 1e6));
}

double clampToRange(double value, double lo, double hi) {
    if (lo > hi) {
        return 0.0;
    }
    return std::max(lo, std::min(value, hi));
}

Vec3 quatToRpy(const Quat& quat) {
    const double w = quat.w(), x = quat.x(), y = quat.y(), z = quat.z();
    const double roll = std::atan2(
        2.0 * (w * x + y * z),
        1.0 - 2.0 * (x * x + y * y));
    const double pitch = std::asin(std::clamp(
        2.0 * (w * y - z * x), -1.0, 1.0));
    const double yaw = std::atan2(
        2.0 * (w * z + x * y),
        1.0 - 2.0 * (y * y + z * z));
    return Vec3(roll, pitch, yaw);
}

} // namespace

// 仿真电机总线：接口仍然是转子侧 MotorCommand/MotorFeedback。
// 内部把转子侧 PD 换成关节力矩写进 MuJoCo ctrl，再把关节状态换回转子侧。
class SimBus final : public MotorBus, public ImuSource {
public:
    SimBus(std::string model_path, double loop_hz, bool view,
           double base_z)
        : model_path_(std::move(model_path)),
          loop_hz_(loop_hz),
          view_(view),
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

        const int root = mj_name2id(model_, mjOBJ_JOINT, "root");
        if (root < 0 || model_->jnt_type[root] != mjJNT_FREE) {
            std::fprintf(stderr, "[sim] expected a free joint named 'root'\n");
            close();
            return false;
        }
        root_qpos_adr_ = model_->jnt_qposadr[root];
        root_dof_adr_ = model_->jnt_dofadr[root];
        root_body_ = model_->jnt_bodyid[root];
        bindImu(root_body_);

        // 仿真模型的 base 为自由关节，从站立高度开始。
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
        }

        n_ = n;
        if (model_->nkey > 0) {
            mj_resetDataKeyframe(model_, data_, 0);
        } else {
            mj_resetData(model_, data_);
        }
        data_->qpos[root_qpos_adr_ + 2] = base_z_;
        mj_forward(model_, data_);
        imu_stamp_us_ = simStampUs(data_->time);
        std::printf("[sim] base_z=%.4f m\n", data_->qpos[root_qpos_adr_ + 2]);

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
        if (snapshot_ != nullptr) {
            mj_deleteData(snapshot_);
            snapshot_ = nullptr;
        }
        if (data_ != nullptr) {
            mj_deleteData(data_);
            data_ = nullptr;
        }
        if (model_ != nullptr) {
            mj_deleteModel(model_);
            model_ = nullptr;
        }
        n_ = 0;
        floor_ = -1;
        shadowEnabled_ = false;
        substeps_ = 1;
        root_qpos_adr_ = -1;
        root_dof_adr_ = -1;
        quat_adr_ = -1;
        gyro_adr_ = -1;
        acc_adr_ = -1;
        imu_stamp_us_ = 0;
        previous_joints_ = JointSample{};
        latest_joints_ = JointSample{};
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
            // 当前模型的 IMU 读数来自最后一个子步积分前。
            if (s == substeps_ - 1) {
                imu_stamp_us_ = simStampUs(data_->time);
                if (shadowEnabled_) {
                    const auto* q = data_->qpos + root_qpos_adr_;
                    shadowTruth_.basePosition = Eigen::Map<const Vec3>(q);
                    shadowTruth_.bodyToWorld = Quat(q[3], q[4], q[5], q[6]);
                    shadowTruth_.baseVelocity = Eigen::Map<const Vec3>(data_->qvel + root_dof_adr_);
                }
            }
            mj_step(model_, data_);
        }
        if (shadowEnabled_) {
            // 最后一子步的力与运动学缓存对应积分前的 IMU 样本。
            mj_subtreeVel(model_, data_);
            shadowTruth_.stampUs = imu_stamp_us_;
            shadowTruth_.com = Eigen::Map<const Vec3>(data_->subtree_com + 3 * root_body_);
            shadowTruth_.comVelocity = Eigen::Map<const Vec3>(data_->subtree_linvel + 3 * root_body_);
            readFootForces(data_, shadowTruth_.normalForce);
        }

        previous_joints_ = latest_joints_;
        latest_joints_.stamp_us = simStampUs(data_->time);
        latest_joints_.count = n;
        for (int i = 0; i < n; ++i) {
            const MotorConfig& c = cfg_[i];
            const int act = act_[i];

            const double q_joint = data_->qpos[qpos_adr_[i]];
            const double dq_joint = data_->qvel[dof_adr_[i]];
            const double gear = model_->actuator_gear[6 * act];
            const double tau_joint = data_->actuator_force[act] * gear;

            latest_joints_.q[i] = q_joint;
            latest_joints_.dq[i] = dq_joint;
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

    bool jointSampleAt(uint64_t stamp_us, JointSample& out) const override {
        out = JointSample{};
        const auto& previous = previous_joints_;
        const auto& latest = latest_joints_;
        if (previous.count == 0 || latest.stamp_us <= previous.stamp_us ||
            stamp_us < previous.stamp_us || stamp_us > latest.stamp_us) {
            return false;
        }

        const double fraction = static_cast<double>(stamp_us - previous.stamp_us) /
                                static_cast<double>(latest.stamp_us - previous.stamp_us);
        JointSample sample;
        for (int i = 0; i < latest.count; ++i) {
            sample.q[i] = previous.q[i] + fraction * (latest.q[i] - previous.q[i]);
            sample.dq[i] = previous.dq[i] + fraction * (latest.dq[i] - previous.dq[i]);
            if (!std::isfinite(sample.q[i]) || !std::isfinite(sample.dq[i])) return false;
        }
        sample.stamp_us = stamp_us;
        sample.count = latest.count;
        out = sample;
        return true;
    }

    uint64_t simulationStampUs() const override { return latest_joints_.stamp_us; }

    bool baseState(BaseState& out) const override {
        out = BaseState{};
        if (!data_ || root_qpos_adr_ < 0 || root_dof_adr_ < 0) return false;

        const auto* pos = data_->qpos + root_qpos_adr_;
        const auto* vel = data_->qvel + root_dof_adr_;
        const Quat body_to_world(pos[3], pos[4], pos[5], pos[6]);
        // 按自由基座的前向投影定义航向，与 IMU 安装方向无关。
        const Vec2 heading = (body_to_world * Vec3::UnitX()).head<2>();
        const double length = heading.norm();
        if (!(length > 1e-12) || !std::isfinite(length)) return false;
        const Vec2 forward = heading / length;

        out.vel_body = Vec2(forward.x() * vel[0] + forward.y() * vel[1],
                            -forward.y() * vel[0] + forward.x() * vel[1]);
        out.pos_world = Vec2(pos[0], pos[1]);
        out.pos_z = pos[2];
        return true;
    }

    bool configureStateShadow(StateEstimatorModel& out) override {
        if (!data_ || n_ != kMaxMotors || quat_adr_ < 0 || !bindGround()) return false;
        const int imuSite = mj_name2id(model_, mjOBJ_SITE, "imu_site");
        if (!Eigen::Map<const Vec3>(model_->site_pos + 3 * imuSite).isZero(1e-9)) return false;

        // 仅从 MJCF 零位几何读取质量和力臂，工作时由同步主动关节反解闭链。
        std::unique_ptr<mjData, decltype(&mj_deleteData)> nominal(mj_makeData(model_), mj_deleteData);
        if (!nominal) return false;
        auto* root = nominal->qpos + root_qpos_adr_;
        std::fill_n(root, 7, 0.0);
        root[3] = 1.0;
        mj_kinematics(model_, nominal.get());
        out.baseCenter = Eigen::Map<const Vec3>(nominal->xipos + 3 * root_body_);
        out.baseMass = model_->body_mass[root_body_];
        out.totalMass = model_->body_subtreemass[root_body_];
        out.groundHeight = nominal->geom_xpos[3 * floor_ + 2];
        double mass = out.baseMass;
        for (int i = 0; i < kMaxLegs; ++i) {
            out.footRadius[i] = model_->geom_size[3 * foot_geoms_[i]];
            for (int j = 0; j < kDofPerLeg; ++j) {
                const int active = model_->actuator_trnid[2 * act_[i * kDofPerLeg + j]];
                const std::string passiveName = std::string(kLegNames[i]) + (j == 0 ? "_calf_rear_joint" : "_calf_front_joint");
                const int passive = mj_name2id(model_, mjOBJ_JOINT, passiveName.c_str());
                if (passive < 0) return false;
                const int thigh = model_->jnt_bodyid[active], calf = model_->jnt_bodyid[passive];
                if (model_->body_parentid[calf] != thigh) return false;
                const Vec3 hip = Eigen::Map<const Vec3>(nominal->xanchor + 3 * active);
                const Vec3 knee = Eigen::Map<const Vec3>(nominal->xanchor + 3 * passive);
                out.branches[i][j] = {hip, knee - hip,
                    Eigen::Map<const Vec3>(nominal->xipos + 3 * thigh) - hip,
                    Eigen::Map<const Vec3>(nominal->xipos + 3 * calf) - knee,
                    model_->body_mass[thigh], model_->body_mass[calf]};
                if (j == 0) {
                    const int foot = foot_geoms_[i];
                    if (model_->geom_bodyid[foot] != calf || model_->geom_type[foot] != mjGEOM_SPHERE) return false;
                    out.footFromRearKnee[i] = Eigen::Map<const Vec3>(nominal->geom_xpos + 3 * foot) - knee;
                }
                mass += model_->body_mass[thigh] + model_->body_mass[calf];
            }
        }
        shadowEnabled_ = std::abs(mass - out.totalMass) < 1e-8 && out.totalMass > 0.0;
        return shadowEnabled_;
    }

    bool stateShadowTruth(StateEstimatorTruth& out) const override {
        if (!shadowEnabled_ || shadowTruth_.stampUs == 0) return false;
        out = shadowTruth_;
        return true;
    }

    bool standObservation(StandObservation& out) override {
        if (!data_ || n_ != kMaxMotors) return false;
        if (!snapshot_) {
            if (!bindGround()) return false;
            snapshot_ = mj_makeData(model_);
            if (!snapshot_) return false;
            state_buffer_.resize(mj_stateSize(model_, mjSTATE_INTEGRATION));
        }

        // mj_step 积分后的 qpos 和上一步求出的接触不能混用。
        mj_getState(model_, data_, state_buffer_.data(), mjSTATE_INTEGRATION);
        mj_setState(model_, snapshot_, state_buffer_.data(), mjSTATE_INTEGRATION);
        mj_forward(model_, snapshot_);
        mj_subtreeVel(model_, snapshot_);
        const mjData* sample = snapshot_;
        out.stampUs = simStampUs(sample->time);
        out.com = Eigen::Map<const Vec3>(sample->subtree_com + 3 * root_body_);
        out.basePosition = Eigen::Map<const Vec3>(sample->xpos + 3 * root_body_);
        out.comVelocity = Eigen::Map<const Vec3>(sample->subtree_linvel + 3 * root_body_);
        const auto* q = sample->xquat + 4 * root_body_;
        out.bodyToWorld = Quat(q[0], q[1], q[2], q[3]);
        mjtNum velocity[6];
        mj_objectVelocity(model_, sample, mjOBJ_BODY, root_body_, velocity, 0);
        out.angularVelocity = Eigen::Map<const Vec3>(velocity);

        out.groundHeight = sample->geom_xpos[3 * floor_ + 2];
        for (int leg = 0; leg < kMaxLegs; ++leg) {
            out.footCenter[leg] = Eigen::Map<const Vec3>(sample->geom_xpos + 3 * foot_geoms_[leg]);
        }
        readFootForces(sample, out.normalForce, &out.contactPoint);
        out.appliedTorqueMax = 0.0;
        for (int i = 0; i < n_; ++i) {
            out.appliedTorqueMax = std::max(out.appliedTorqueMax,
                                           std::abs(sample->qfrc_actuator[dof_adr_[i]]));
        }
        return out.com.allFinite() && out.comVelocity.allFinite() &&
               out.bodyToWorld.coeffs().allFinite() && out.angularVelocity.allFinite();
    }

    bool latest(ImuSample& out) const override {
        out = ImuSample{};
        if (!data_ || quat_adr_ < 0 || gyro_adr_ < 0 || acc_adr_ < 0) return false;

        const auto* q = data_->sensordata + quat_adr_;
        const auto* g = data_->sensordata + gyro_adr_;
        const auto* a = data_->sensordata + acc_adr_;
        const Quat imu_to_world(q[0], q[1], q[2], q[3]);
        const Vec3 gyro = imu_to_body_ * Vec3(g[0], g[1], g[2]);
        const Vec3 acc = imu_to_body_ * Vec3(a[0], a[1], a[2]);
        const double norm = imu_to_world.norm();
        if (!std::isfinite(norm) || norm <= 1e-12 ||
            !gyro.allFinite() || !acc.allFinite()) {
            return false;
        }

        out.quat = (imu_to_world.normalized() * imu_to_body_.conjugate()).normalized();
        out.rpy = quatToRpy(out.quat);
        out.omega_body = gyro;
        out.acc_body = acc;
        out.stamp_us = imu_stamp_us_;
        out.valid = true;
        return true;
    }

private:
    bool bindGround() {
        const int floor = mj_name2id(model_, mjOBJ_GEOM, "floor");
        if (floor < 0) return false;
        for (int leg = 0; leg < kMaxLegs; ++leg) {
            const std::string name = std::string(kLegNames[leg]) + "_foot";
            foot_geoms_[leg] = mj_name2id(model_, mjOBJ_GEOM, name.c_str());
            if (foot_geoms_[leg] < 0) return false;
        }
        floor_ = floor;
        return true;
    }

    void readFootForces(const mjData* sample, std::array<double, kMaxLegs>& normal,
                        std::array<Vec3, kMaxLegs>* points = nullptr) const {
        normal.fill(0.0);
        if (points) points->fill(Vec3::Zero());
        for (int i = 0; i < sample->ncon; ++i) {
            const auto& contact = sample->contact[i];
            if (contact.efc_address < 0) continue;
            const int foot = contact.geom[0] == floor_ ? contact.geom[1] :
                             contact.geom[1] == floor_ ? contact.geom[0] : -1;
            if (foot < 0) continue;
            const auto it = std::find(foot_geoms_.begin(), foot_geoms_.end(), foot);
            if (it == foot_geoms_.end()) continue;
            const auto leg = it - foot_geoms_.begin();
            mjtNum force[6];
            mj_contactForce(model_, sample, i, force);
            normal[leg] += force[0];
            if (points) (*points)[leg] += force[0] * Eigen::Map<const Vec3>(contact.pos);
        }
        if (points) {
            for (int leg = 0; leg < kMaxLegs; ++leg) {
                if (normal[leg] > 0.0) (*points)[leg] /= normal[leg];
            }
        }
    }

    void bindImu(int base_body) {
        const int site = mj_name2id(model_, mjOBJ_SITE, "imu_site");
        if (site < 0 || model_->site_bodyid[site] != base_body) {
            std::fprintf(stderr, "[sim] IMU unavailable: imu_site must be attached to the base\n");
            return;
        }

        auto sensorId = [&](const char* name, int type, int dim) {
            const int id = mj_name2id(model_, mjOBJ_SENSOR, name);
            if (id < 0 || model_->sensor_type[id] != type ||
                model_->sensor_dim[id] != dim ||
                model_->sensor_objtype[id] != mjOBJ_SITE ||
                model_->sensor_objid[id] != site || model_->sensor_refid[id] >= 0) {
                std::fprintf(stderr, "[sim] IMU unavailable: missing or incompatible '%s'\n", name);
                return -1;
            }
            return id;
        };
        const int quat = sensorId("imu_quat", mjSENS_FRAMEQUAT, 4);
        const int gyro = sensorId("imu_gyro", mjSENS_GYRO, 3);
        const int acc = sensorId("imu_acc", mjSENS_ACCELEROMETER, 3);
        if (quat < 0 || gyro < 0 || acc < 0) return;

        const auto* mount = model_->site_quat + 4 * site;
        imu_to_body_ = Quat(mount[0], mount[1], mount[2], mount[3]).normalized();
        quat_adr_ = model_->sensor_adr[quat];
        gyro_adr_ = model_->sensor_adr[gyro];
        acc_adr_ = model_->sensor_adr[acc];
    }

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
        glfwPollEvents();
        if (glfwWindowShouldClose(window_) != 0) {
            closeViewer();
            return;
        }
        const auto now = std::chrono::steady_clock::now();
        if (now < nextFrame_) return;
        nextFrame_ = now + std::chrono::milliseconds(33);
        glfwMakeContextCurrent(window_);
        int width = 0;
        int height = 0;
        glfwGetFramebufferSize(window_, &width, &height);
        if (width <= 0 || height <= 0) return;
        mjv_updateScene(model_, data_, &opt_, nullptr, &cam_, mjCAT_ALL, &scn_);
        mjrRect viewport{0, 0, width, height};
        mjr_render(viewport, &scn_, &con_);
        glfwSwapBuffers(window_);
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
    double base_z_ = 0.0;
    mjModel* model_ = nullptr;
    mjData* data_ = nullptr;
    mjData* snapshot_ = nullptr;
    std::vector<mjtNum> state_buffer_;
    int n_ = 0;
    int substeps_ = 1;
    int root_qpos_adr_ = -1;
    int root_dof_adr_ = -1;
    int root_body_ = -1;
    int floor_ = -1;
    std::array<int, kMaxLegs> foot_geoms_{};
    int quat_adr_ = -1;
    int gyro_adr_ = -1;
    int acc_adr_ = -1;
    Quat imu_to_body_ = Quat::Identity();
    uint64_t imu_stamp_us_ = 0;
    JointSample previous_joints_;
    JointSample latest_joints_;
    bool shadowEnabled_ = false;
    StateEstimatorTruth shadowTruth_;

    std::array<MotorConfig, kMaxMotors> cfg_{};
    std::array<int, kMaxMotors> act_{};
    std::array<int, kMaxMotors> qpos_adr_{};
    std::array<int, kMaxMotors> dof_adr_{};
    BusStats stats_{};

#if defined(QUADRUPED_WITH_GLFW)
    GLFWwindow* window_ = nullptr;
    std::chrono::steady_clock::time_point nextFrame_{};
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

SimBackend makeSimBus(const std::string& model_path, double loop_hz, bool view,
                      double base_z) {
#if defined(QUADRUPED_WITH_SIM)
    auto bus = std::make_unique<SimBus>(model_path, loop_hz, view, base_z);
    const ImuSource* imu = bus.get();
    return {std::move(bus), imu};
#else
    (void)model_path;
    (void)loop_hz;
    (void)view;
    (void)base_z;
    return {};
#endif
}

} // namespace quadruped
