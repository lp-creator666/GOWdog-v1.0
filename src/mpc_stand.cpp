#include "mpc_stand.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace quadruped::mpc {
namespace {

constexpr double kIyy = 0.41437;  // 站立构型的等效俯仰惯量，kg·m²
constexpr double kTorqueLimit = 4.0;  // 与运行 MJCF 的关节侧上限一致
constexpr uint64_t kWarmupUs = 1000000;
constexpr uint64_t kSolvePeriodUs = 20000;
constexpr double kDt = kSolvePeriodUs * 1e-6;
constexpr int kHorizon = 8;
constexpr double kContactForce = 5.0;
constexpr double kRollKp = 24.0;  // N·m/rad
constexpr double kRollKd = 3.0;   // N·m·s/rad
constexpr double kRollMomentWeight = 2.0;
constexpr double kHeightIntegral = 1.8;  // 1/s
constexpr double kMaxHeightTrim = 0.02;  // m

}  // namespace

void StandController::clearCommand() {
    forces_.reset();
    nextSolveUs_ = 0;
}

bool StandController::step(const StandObservation& obs,
                           const std::array<Mat2, kMaxLegs>& jacobians,
                           bool jacobiansValid, std::array<Vec2, kMaxLegs>& torque) {
    if (obs.stampUs < kWarmupUs) return false;
    if (!jacobiansValid) {
        clearCommand();
    } else if (update(obs, jacobians, torque)) {
        ++stats_.activeCycles;
        return true;
    }
    ++stats_.fallbackCycles;
    return false;
}

bool StandController::update(const StandObservation& obs,
                             const std::array<Mat2, kMaxLegs>& jacobians,
                             std::array<Vec2, kMaxLegs>& torque) {
    const auto R = obs.bodyToWorld.toRotationMatrix();
    if (R(2, 2) < 0.8) {
        clearCommand();
        return false;
    }
    std::array<Mat2, kMaxLegs> maps;
    for (int leg = 0; leg < kMaxLegs; ++leg) {
        if (!(obs.normalForce[leg] > kContactForce) || !jacobians[leg].allFinite()) {
            clearCommand();
            return false;
        }
        maps[leg] = groundReactionToTorque(jacobians[leg], R);
    }

    if (!target_) {
        target_ = State::Zero();
        (*target_)(0) = obs.com.x();
        (*target_)(1) = obs.com.z();
    }

    if (obs.stampUs >= nextSolveUs_) {
        using Clock = std::chrono::steady_clock;
        const auto begin = Clock::now();
        nextSolveUs_ = obs.stampUs + kSolvePeriodUs;

        const double yaw = std::atan2(R(1, 0), R(0, 0));
        const double pitch = std::asin(std::clamp(-R(2, 0), -1.0, 1.0));
        const double roll = std::atan2(R(2, 1), R(2, 2));
        const auto& w = obs.angularVelocity;
        const double pitchRate = -std::sin(yaw) * w.x() + std::cos(yaw) * w.y();
        const double rollRate = (std::cos(yaw) * w.x() + std::sin(yaw) * w.y()) / std::cos(pitch);
        const double rollMoment = -kRollKp * roll - kRollKd * rollRate;
        State x0;
        x0 << obs.com.x(), obs.com.z(), pitch, obs.comVelocity.x(), obs.comVelocity.z(), pitchRate;
        State Q;
        Q << 240, 4000, 250, 20, 80, 5;

        StageReference stage;
        stage.nextState = *target_;
        // 用有界积分修正简化受力模型造成的站高静差。
        const double trim = std::clamp(heightTrim_ + kHeightIntegral * kDt * (stage.nextState(1) - x0(1)),
                                       -kMaxHeightTrim, kMaxHeightTrim);
        stage.nextState(1) += trim;
        Arms arms;
        Force rollMap = Force::Zero();
        for (int leg = 0; leg < kMaxLegs; ++leg) {
            const Vec3 arm = obs.contactPoint[leg] - obs.com;
            arms[leg] = Vec2(arm.x(), arm.z());
            rollMap(2 * leg + 1) = arm.y();
            stage.contacts[leg] = {true, 0.6, maps[leg], Vec2::Zero()};
            stage.force(2 * leg + 1) = mass_ * 9.81 / kMaxLegs;
        }
        const StepModel model = makeStep(kDt, mass_, kIyy, arms);
        const auto prediction = buildPrediction(std::vector<StepModel>(kHorizon, model), x0);
        auto qp = buildQp(prediction, std::vector<StageReference>(kHorizon, stage),
                          Q, Force::Constant(0.002), kTorqueLimit);
        // 首步竖直力分配同时提供横滚力矩。后续步沿用纵向预测。
        qp.H.topLeftCorner<8, 8>() += 2.0 * kRollMomentWeight * rollMap * rollMap.transpose();
        qp.h.head<8>() -= 2.0 * kRollMomentWeight * rollMoment * rollMap;
        const auto solution = solveQp(qp);
        const double elapsed = std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
        stats_.maxSolveMs = std::max(stats_.maxSolveMs, elapsed);
        forces_.reset();
        if (solution) {
            forces_ = solution->head<8>();
            heightTrim_ = trim;
            ++stats_.solves;
        } else {
            ++stats_.solveFailures;
        }
    }

    if (!forces_) return false;
    for (int leg = 0; leg < kMaxLegs; ++leg) {
        const Vec2 command = maps[leg] * forces_->segment<2>(2 * leg);
        if (!command.allFinite() || command.cwiseAbs().maxCoeff() > kTorqueLimit + 1e-4) {
            clearCommand();
            return false;
        }
        torque[leg] = command.cwiseMax(-kTorqueLimit).cwiseMin(kTorqueLimit);
    }
    return true;
}

}  // namespace quadruped::mpc
