#include "mpc_trot.hpp"

#include <algorithm>
#include <bitset>
#include <chrono>
#include <cmath>
#include <cstdio>

namespace quadruped::mpc {
namespace {

constexpr int kHorizon = 10;
constexpr double kContactForce = 5.0;  // 与仿真站立和承重观测相同，N
constexpr double kTorqueLimit = TrotHandoff::kTorqueLimit;
constexpr double kIyy = 0.41437;
constexpr double kForwardVelocityWeight = 160.0;
constexpr uint64_t kMaxPlanAgeUs = TrotShadow::kSolvePeriodUs + 5000;

unsigned loadedFeet(const StandObservation& obs) {
    unsigned mask = 0;
    for (int leg = 0; leg < kMaxLegs; ++leg) {
        if (obs.normalForce[leg] > kContactForce) mask |= 1u << leg;
    }
    return mask;
}

}  // namespace

std::nullopt_t TrotHandoff::reject(uint64_t& count) {
    ++count;
    blend_ = 0.0;
    return std::nullopt;
}

std::optional<TrotCommand> TrotHandoff::update(const std::optional<TrotPlan>& plan, const StandObservation* obs,
                                               unsigned planned, const std::array<Mat2, kMaxLegs>& jacobians,
                                               unsigned validJacobians) {
    if (!obs) {
        support_ = 0;
        return reject(unavailable_);
    }
    const unsigned support = planned & loadedFeet(*obs);
    if (support != support_) {
        support_ = support;
        contactSinceUs_ = obs->stampUs;
    }
    if (!plan) return reject(unavailable_);
    if (plan->stampUs > obs->stampUs || obs->stampUs - plan->stampUs > kMaxPlanAgeUs)
        return reject(expired_);
    if (plan->support != support || plan->stampUs < contactSinceUs_ || std::bitset<kMaxLegs>(support).count() < 2)
        return reject(contactChanged_);

    const Eigen::Matrix3d R = obs->bodyToWorld.toRotationMatrix();
    if (R(2, 2) < 0.8 || (support & validJacobians) != support) return reject(unavailable_);
    TrotCommand command;
    command.support = support;
    for (int leg = 0; leg < kMaxLegs; ++leg) {
        command.torque[leg].setZero();
        if (((support >> leg) & 1u) == 0) continue;
        const Vec2 tau = groundReactionToTorque(jacobians[leg], R) * plan->firstForce.segment<2>(2 * leg);
        if (!tau.allFinite() || tau.cwiseAbs().maxCoeff() > kTorqueLimit + 1e-4)
            return reject(torqueLimit_);
        command.torque[leg] = tau.cwiseMax(-kTorqueLimit).cwiseMin(kTorqueLimit);
    }
    // 有效解恢复时用四拍从 VMC 过渡到 MPC，失效时立即回退。
    blend_ = std::min(1.0, blend_ + 0.25);
    command.blend = blend_;
    ++accepted_;
    if (blend_ == 1.0) ++full_;
    maxAgeUs_ = std::max(maxAgeUs_, obs->stampUs - plan->stampUs);
    return command;
}

void TrotHandoff::print(bool closedLoop) const {
    std::printf("mpc trot handoff: mode=%s eligible=%llu full=%llu rejected=%llu unavailable=%llu "
                "expired=%llu contact=%llu torque=%llu max_age_ms=%.1f\n",
                closedLoop ? "closed" : "shadow", static_cast<unsigned long long>(accepted_),
                static_cast<unsigned long long>(full_),
                static_cast<unsigned long long>(unavailable_ + expired_ + contactChanged_ + torqueLimit_),
                static_cast<unsigned long long>(unavailable_), static_cast<unsigned long long>(expired_),
                static_cast<unsigned long long>(contactChanged_), static_cast<unsigned long long>(torqueLimit_),
                maxAgeUs_ * 1e-3);
}

std::optional<TrotPlan> TrotShadow::sample(const StandObservation& obs, const RobotConfig& cfg,
                                           const std::array<TrotFootPreview, kMaxLegs>& feet) {
    const auto begin = std::chrono::steady_clock::now();
    const Eigen::Matrix3d R = obs.bodyToWorld.toRotationMatrix();
    if (R(2, 2) < 0.8) {
        ++skipped_;
        return std::nullopt;
    }
    if (!heightRef_) heightRef_ = obs.com.z();
    const double yaw = std::atan2(R(1, 0), R(0, 0));
    const double pitch = std::asin(std::clamp(-R(2, 0), -1.0, 1.0));
    const auto& w = obs.angularVelocity;
    const double pitchRate = -std::sin(yaw) * w.x() + std::cos(yaw) * w.y();
    State x0;
    x0 << obs.com.x(), obs.com.z(), pitch, obs.comVelocity.x(), obs.comVelocity.z(), pitchRate;
    State Q;
    Q << 240, 4000, 250, kForwardVelocityWeight, 80, 5;

    const double speed = cfg.vmc.v_ref;
    const double period = cfg.gait.period;
    const double duty = cfg.gait.duty;
    const double overlap = duty - 0.5;
    std::array<Vec3, kMaxLegs> currentPoint, landingPoint;
    std::array<Mat2, kMaxLegs> currentMap, landingMap;
    lastPlan_ = 0;
    lastMeasured_ = loadedFeet(obs);
    for (int leg = 0; leg < kMaxLegs; ++leg) {
        const bool loaded = (lastMeasured_ >> leg) & 1u;
        if (feet[leg].phase < duty) lastPlan_ |= 1u << leg;
        currentPoint[leg] = loaded ? obs.contactPoint[leg] : obs.footCenter[leg];
        if (!loaded) currentPoint[leg].z() = obs.groundHeight;
        landingPoint[leg] = obs.basePosition + R * feet[leg].landingOffsetBody;
        landingPoint[leg].x() += speed * (1.0 - feet[leg].phase) * period;
        landingPoint[leg].z() = obs.groundHeight;
        currentMap[leg] = groundReactionToTorque(feet[leg].currentJ, R);
        landingMap[leg] = groundReactionToTorque(feet[leg].landingJ, R);
    }
    lastUsed_ = lastPlan_ & lastMeasured_;
    if (lastUsed_ != lastPlan_) ++missingContact_;

    std::vector<StepModel> models;
    std::vector<StageReference> reference(kHorizon);
    models.reserve(kHorizon);
    for (int k = 0; k < kHorizon; ++k) {
        auto& stage = reference[k];
        stage.nextState << obs.com.x() + (k + 1) * kDt * speed, *heightRef_, 0.0, speed, 0.0, 0.0;
        const Vec3 refCom = k == 0 ? obs.com :
            Vec3(obs.com.x() + k * kDt * speed, obs.com.y(), *heightRef_);
        Arms arms;
        int supportCount = 0;
        double weightSum = 0.0;
        for (int leg = 0; leg < kMaxLegs; ++leg) {
            const double unwrapped = feet[leg].phase + k * kDt / period;
            const bool landed = unwrapped >= 1.0;
            const double phase = std::fmod(unwrapped, 1.0);
            const bool active = k == 0 ? ((lastUsed_ >> leg) & 1u) != 0 : phase < duty;
            const Vec3 arm = (landed ? landingPoint[leg] : currentPoint[leg]) - refCom;
            arms[leg] = Vec2(arm.x(), arm.z());
            stage.contacts[leg] = {active, 0.6, landed ? landingMap[leg] : currentMap[leg], Vec2::Zero()};
            if (landed && active && unwrapped - kDt / period < 1.0) ++plannedLandings_;
            if (active) {
                ++supportCount;
                const double weight = std::min({phase, duty - phase, overlap}) / overlap;
                stage.force(2 * leg + 1) = weight;
                weightSum += weight;
            }
        }
        for (int leg = 0; leg < kMaxLegs; ++leg) {
            if (!stage.contacts[leg].active) continue;
            auto& fz = stage.force(2 * leg + 1);
            fz = cfg.mass * 9.81 * (weightSum > 1e-9 ? fz / weightSum : 1.0 / supportCount);
        }
        auto model = makeStep(kDt, cfg.mass, kIyy, arms);
        // 非承重脚在 QP 中的力固定为零，提前去掉它对预测状态的耦合。
        for (int leg = 0; leg < kMaxLegs; ++leg) {
            if (!stage.contacts[leg].active) model.B.middleCols<2>(2 * leg).setZero();
        }
        models.push_back(model);
    }

    auto qp = buildQp(buildPrediction(models, x0), reference, Q, Force::Constant(0.002), kTorqueLimit);
    // 首步也预留横滚恢复的目标，换载时由约束和代价决定能实现多少。
    Force rollMap = Force::Zero();
    for (int leg = 0; leg < kMaxLegs; ++leg) {
        if (reference.front().contacts[leg].active)
            rollMap(2 * leg + 1) = currentPoint[leg].y() - obs.com.y();
    }
    const double roll = std::atan2(R(2, 1), R(2, 2));
    const double rollRate = (std::cos(yaw) * w.x() + std::sin(yaw) * w.y()) / std::cos(pitch);
    const double rollMoment = -24.0 * roll - 3.0 * rollRate;
    qp.H.topLeftCorner<8, 8>() += 4.0 * rollMap * rollMap.transpose();
    qp.h.head<8>() -= 4.0 * rollMoment * rollMap;
    const auto solution = solveQp(qp);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
    maxSolveMs_ = std::max(maxSolveMs_, ms);
    if (!solution) {
        ++failed_;
        return std::nullopt;
    }
    ++solved_;

    double firstTorque = 0.0, firstFz = 0.0;
    int firstSupportCount = 0;
    for (int k = 0; k < kHorizon; ++k) {
        for (int leg = 0; leg < kMaxLegs; ++leg) {
            const auto& contact = reference[k].contacts[leg];
            const Vec2 force = solution->segment<2>(8 * k + 2 * leg);
            if (!contact.active) {
                absentForceMax_ = std::max(absentForceMax_, force.cwiseAbs().maxCoeff());
                continue;
            }
            const double peak = (contact.forceToTorque * force).cwiseAbs().maxCoeff();
            horizonTorqueMax_ = std::max(horizonTorqueMax_, peak);
            if (k == 0) {
                ++firstSupportCount;
                firstTorque = std::max(firstTorque, peak);
                firstFz += force.y();
            }
        }
    }
    firstTorqueMax_ = std::max(firstTorqueMax_, firstTorque);
    if (firstTorque >= kTorqueLimit - 0.01) ++nearLimit_;
    if (firstSupportCount == 2) {
        twoFootFzMin_ = twoFootSolutions_ == 0 ? firstFz : std::min(twoFootFzMin_, firstFz);
        twoFootFzMax_ = std::max(twoFootFzMax_, firstFz);
        ++twoFootSolutions_;
        twoFootTorqueMax_ = std::max(twoFootTorqueMax_, firstTorque);
    }
    return TrotPlan{obs.stampUs, lastUsed_, solution->head<8>()};
}

void TrotShadow::print(uint64_t invalid, uint64_t dropped) const {
    std::printf("mpc trot shadow: plan=0x%x measured=0x%x used=0x%x solves=%llu failures=%llu skipped=%llu "
                "dropped=%llu missing_contact=%llu two_foot=%llu near_limit=%llu planned_landings=%llu "
                "zero_force_error=%.3g first_tau=%.4f two_foot_tau=%.4f two_foot_fz=[%.2f,%.2f] "
                "horizon_tau=%.4f max_solve_ms=%.3f\n",
                lastPlan_, lastMeasured_, lastUsed_, static_cast<unsigned long long>(solved_),
                static_cast<unsigned long long>(failed_), static_cast<unsigned long long>(skipped_ + invalid),
                static_cast<unsigned long long>(dropped),
                static_cast<unsigned long long>(missingContact_),
                static_cast<unsigned long long>(twoFootSolutions_), static_cast<unsigned long long>(nearLimit_),
                static_cast<unsigned long long>(plannedLandings_), absentForceMax_, firstTorqueMax_,
                twoFootTorqueMax_, twoFootFzMin_, twoFootFzMax_, horizonTorqueMax_, maxSolveMs_);
}

TrotShadowWorker::TrotShadowWorker(const RobotConfig& cfg)
    : cfg_(cfg), thread_(&TrotShadowWorker::run, this) {}

TrotShadowWorker::~TrotShadowWorker() { join(); }

void TrotShadowWorker::submit(const StandObservation& observation,
                             const std::array<TrotFootPreview, kMaxLegs>& feet) {
    {
        const std::lock_guard lock(mutex_);
        if (pending_) ++dropped_;
        pending_ = Sample{observation, feet};
    }
    wake_.notify_one();
}

void TrotShadowWorker::skip() {
    const std::lock_guard lock(mutex_);
    ++skipped_;
}

std::optional<TrotPlan> TrotShadowWorker::latestPlan() const {
    const std::lock_guard lock(mutex_);
    return plan_;
}

void TrotShadowWorker::print() const {
    TrotShadow snapshot;
    uint64_t skipped, dropped;
    {
        const std::lock_guard lock(mutex_);
        snapshot = latest_;
        skipped = skipped_;
        dropped = dropped_;
    }
    snapshot.print(skipped, dropped);
}

void TrotShadowWorker::run() {
    try {
        TrotShadow shadow;
        while (true) {
            Sample input;
            {
                std::unique_lock lock(mutex_);
                wake_.wait(lock, [this] { return stopping_ || pending_.has_value(); });
                if (!pending_) return;
                input = *pending_;
                pending_.reset();
            }
            const auto plan = shadow.sample(input.observation, cfg_, input.feet);
            const std::lock_guard lock(mutex_);
            latest_ = shadow;
            plan_ = plan;
        }
    } catch (...) {
        const std::lock_guard lock(mutex_);
        plan_.reset();
        error_ = std::current_exception();
    }
}

void TrotShadowWorker::join() {
    if (!thread_.joinable()) return;
    {
        const std::lock_guard lock(mutex_);
        stopping_ = true;
    }
    wake_.notify_one();
    thread_.join();
}

bool TrotShadowWorker::finish() {
    join();
    print();
    if (error_) std::rethrow_exception(error_);
    return latest_.hasSolution();
}

}  // namespace quadruped::mpc
