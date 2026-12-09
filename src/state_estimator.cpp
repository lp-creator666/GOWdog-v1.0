#include "state_estimator.hpp"

#include <algorithm>
#include <bitset>
#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace quadruped {
namespace {

Vec2 thighTip(const LegConfig& cfg, int branch, double q) {
    const double angle = cfg.alpha_rad[branch] - cfg.axis_sign[branch] * q;
    return cfg.L1 * Vec2(std::cos(angle), std::sin(angle));
}

std::size_t feetCount(unsigned mask) { return std::bitset<kMaxLegs>(mask).count(); }

}  // namespace

StateEstimator::StateEstimator(const RobotConfig& cfg, const StateEstimatorModel& model)
    : model_(model), config_(cfg.legs),
      legs_{Leg(cfg.legs[0], cfg.motors[0], cfg.motors[1]), Leg(cfg.legs[1], cfg.motors[2], cfg.motors[3]),
            Leg(cfg.legs[2], cfg.motors[4], cfg.motors[5]), Leg(cfg.legs[3], cfg.motors[6], cfg.motors[7])} {
    for (int i = 0; i < kMaxLegs; ++i) {
        Vec2 foot, closure;
        if (!legs_[i].fk(Vec2::Zero(), foot, &closure))
            throw std::runtime_error("state estimator: invalid zero-pose geometry");
        for (int j = 0; j < kDofPerLeg; ++j) closedZero_[i][j] = closure - thighTip(config_[i], j, 0.0);
    }
}

bool StateEstimator::bodyKinematics(const std::array<Vec2, kMaxLegs>& angles, Vec3& center,
                                     std::array<FootKinematics, kMaxLegs>& feet) const {
    Vec3 moment = model_.baseMass * model_.baseCenter;
    for (int i = 0; i < kMaxLegs; ++i) {
        Vec2 foot, closure;
        if (!legs_[i].fk(angles[i], foot, &closure)) return false;
        foot += config_[i].hip_xz;
        feet[i].heightReference = Vec3(foot.x(), config_[i].foot_y, foot.y());
        for (int j = 0; j < kDofPerLeg; ++j) {
            const auto& b = model_.branches[i][j];
            const Eigen::AngleAxisd thigh(config_[i].axis_sign[j] * angles[i][j], Vec3::UnitY());
            const Vec2 link = closure - thighTip(config_[i], j, angles[i][j]);
            const Vec2& zero = closedZero_[i][j];
            // 绕机身 +y 转动会使腿平面内从 +x 指向 +z 的角度减小。
            const double angle = std::atan2(link.x() * zero.y() - link.y() * zero.x(), link.dot(zero));
            const Eigen::AngleAxisd calf(angle, Vec3::UnitY());
            const Vec3 knee = b.hip + thigh * b.kneeFromHip;
            moment += (b.hip + thigh * b.thighCenterFromHip) * b.thighMass;
            moment += (knee + calf * b.calfCenterFromKnee) * b.calfMass;
            if (j == 0) {
                feet[i].center = knee + calf * model_.footFromRearKnee[i];
                feet[i].calfAngle = angle;
            }
        }
    }
    center = moment / model_.totalMass;
    return true;
}

std::optional<StateEstimate> StateEstimator::update(const ImuSample& imu, const JointSample& joints,
                                                     unsigned planned, const std::array<double, kMaxLegs>& weights) {
    if (!imu.valid || imu.stamp_us != joints.stamp_us || imu.stamp_us <= lastStampUs_ ||
        joints.count != kMaxMotors) return std::nullopt;

    const Eigen::Matrix3d R = imu.quat.toRotationMatrix();
    std::array<Vec2, kMaxLegs> q, before, after;
    std::array<Vec3, kMaxLegs> legVelocity;
    std::array<double, kMaxLegs> footBottom;
    constexpr double kDerivativeStep = 1e-4;
    for (int i = 0; i < kMaxLegs; ++i) {
        const int slot = i * kDofPerLeg;
        const Vec2 dq(joints.dq[slot], joints.dq[slot + 1]);
        if (!dq.allFinite()) return std::nullopt;
        q[i] = Vec2(joints.q[slot], joints.q[slot + 1]);
        before[i] = q[i] - kDerivativeStep * dq;
        after[i] = q[i] + kDerivativeStep * dq;
    }
    Vec3 offset, previousOffset, nextOffset;
    std::array<FootKinematics, kMaxLegs> feet, previousFeet, nextFeet;
    if (!bodyKinematics(q, offset, feet) || !bodyKinematics(before, previousOffset, previousFeet) ||
        !bodyKinematics(after, nextOffset, nextFeet)) return std::nullopt;
    const double step = 2.0 * kDerivativeStep;
    const Vec3 offsetRate = (nextOffset - previousOffset) / step;
    constexpr double kTwoPi = 6.283185307179586;
    for (int i = 0; i < kMaxLegs; ++i) {
        const Vec3 centerRate = (nextFeet[i].center - previousFeet[i].center) / step;
        const double calfRate = std::remainder(nextFeet[i].calfAngle - previousFeet[i].calfAngle, kTwoPi) / step;
        const Vec3 omega = R * (imu.omega_body + calfRate * Vec3::UnitY());
        // 平地承重时约束足球表面的接触点速度，球心随小腿转动而滚动。
        const Vec3 ballToGround = -model_.footRadius[i] * Vec3::UnitZ();
        legVelocity[i] = -(R * (centerRate + imu.omega_body.cross(feet[i].center)) + omega.cross(ballToGround));
        footBottom[i] = (R * feet[i].heightReference).z() - model_.footRadius[i];
    }

    unsigned contact = 0;
    const double lowest = *std::min_element(footBottom.begin(), footBottom.end());
    Vec3 measuredVelocity = Vec3::Zero();
    double measuredHeight = 0.0, weightSum = 0.0;
    for (int i = 0; i < kMaxLegs; ++i) {
        if ((planned & (1u << i)) == 0 || footBottom[i] - lowest > 0.006) continue;
        contact |= 1u << i;
        measuredVelocity += weights[i] * legVelocity[i];
        measuredHeight += weights[i] * (model_.groundHeight + model_.footRadius[i] - (R * feet[i].center).z());
        weightSum += weights[i];
    }

    const bool supported = feetCount(contact) >= 2 && weightSum > 1e-9;
    const Vec3 acceleration = R * imu.acc_body + Vec3(0.0, 0.0, -9.81);
    const double dt = lastStampUs_ ? (imu.stamp_us - lastStampUs_) * 1e-6 : 0.0;
    if (dt > 0.0 && dt <= 0.05) {
        const Vec3 deltaVelocity = 0.5 * dt * (previousAcceleration_ + acceleration);
        position_.z() += dt * (velocity_.z() + 0.5 * deltaVelocity.z());
        velocity_ += deltaVelocity;
        if (supported) {
            const double pole = std::exp(-dt / 0.12);
            velocity_.head<2>() += (1.0 - pole) * (measuredVelocity.head<2>() / weightSum - velocity_.head<2>());
            // 同一个平地高度残差校正 z 和 vz，使竖直观测器具有两个相同的离散极点。
            const double heightError = measuredHeight / weightSum - position_.z();
            position_.z() += (1.0 - pole * pole) * heightError;
            velocity_.z() += (1.0 - pole) * (1.0 - pole) / dt * heightError;
        }
        position_.head<2>() += dt * velocity_.head<2>();
    } else {
        if (!lastStampUs_ && !supported) return std::nullopt;
        velocity_.setZero();
        lastContact_ = 0;
        lastHeightStampUs_ = 0;
        if (supported) position_.z() = measuredHeight / weightSum;
    }
    if (supported) lastHeightStampUs_ = imu.stamp_us;
    constexpr uint64_t kMaxHeightAgeUs = 25000;
    const bool heightValid = lastHeightStampUs_ && imu.stamp_us - lastHeightStampUs_ <= kMaxHeightAgeUs;

    const unsigned confirmed = contact & lastContact_;
    previousAcceleration_ = acceleration;
    lastStampUs_ = imu.stamp_us;
    lastContact_ = contact;
    return StateEstimate{imu.stamp_us, imu.quat, position_, velocity_, position_ + R * offset,
                         velocity_ + R * (offsetRate + imu.omega_body.cross(offset)), contact, confirmed, heightValid};
}

void StateShadowComparison::record(const StateEstimate& estimate, const StateEstimatorTruth& truth,
                                   unsigned planned) {
    if (estimate.stampUs != truth.stampUs) { skip(); return; }

    ++samples_;
    unsigned measured = 0;
    for (int i = 0; i < kMaxLegs; ++i) {
        if (truth.normalForce[i] > 5.0) measured |= 1u << i;
    }
    const unsigned support = planned & measured;
    plannedMatches_ += planned == support;
    contactMatches_ += estimate.contact == support;
    confirmedMatches_ += estimate.confirmedContact == support;
    falseContact_ += feetCount(estimate.contact & ~support);
    falseConfirmed_ += feetCount(estimate.confirmedContact & ~support);
    missedContact_ += feetCount(support & ~estimate.contact);
    missedConfirmed_ += feetCount(support & ~estimate.confirmedContact);
    maxAttitudeDeg_ = std::max(maxAttitudeDeg_, estimate.bodyToWorld.angularDistance(truth.bodyToWorld) * 180.0 / std::acos(-1.0));
    baseHeightError_ += std::abs(estimate.basePosition.z() - truth.basePosition.z());
    const double comHeightDifference = estimate.com.z() - truth.com.z();
    comHeightError_ += std::abs(comHeightDifference);
    comHeightBias_ += comHeightDifference;
    baseVelocityError_ += (estimate.baseVelocity - truth.baseVelocity).cwiseAbs();
    const Vec3 comVelocityDifference = estimate.comVelocity - truth.comVelocity;
    comVelocityError_ += comVelocityDifference.cwiseAbs();
    comVelocityBias_ += comVelocityDifference;
    comWithoutOffsetError_ += (estimate.baseVelocity - truth.comVelocity).cwiseAbs();
    modelVelocityError_ += ((estimate.comVelocity - estimate.baseVelocity) - (truth.comVelocity - truth.baseVelocity)).cwiseAbs();
    modelPositionError_ += ((estimate.com - estimate.basePosition) - (truth.com - truth.basePosition)).cwiseAbs();
}

void StateShadowComparison::print() const {
    const double n = std::max<uint64_t>(samples_, 1);
    const Vec3 vb = baseVelocityError_ / n, vc = comVelocityError_ / n, v0 = comWithoutOffsetError_ / n;
    const Vec3 vr = modelVelocityError_ / n, pr = modelPositionError_ / n;
    const Vec3 bias = comVelocityBias_ / n;
    std::printf("state shadow: samples=%llu skipped=%llu attitude_max_deg=%.6g base_z_mae=%.5f com_z_mae=%.5f "
                "base_v_mae=(%.5f,%.5f,%.5f) com_v_without_offset_mae=(%.5f,%.5f,%.5f) com_v_mae=(%.5f,%.5f,%.5f) "
                "com_offset_mae=(%.6f,%.6f,%.6f) com_offset_rate_mae=(%.5f,%.5f,%.5f) "
                "com_z_bias=%.5f com_v_bias=(%.5f,%.5f,%.5f) support_match_pct=(%.2f,%.2f,%.2f) "
                "contact_fp=(%u,%u) contact_fn=(%u,%u)\n",
                static_cast<unsigned long long>(samples_), static_cast<unsigned long long>(skipped_),
                maxAttitudeDeg_, baseHeightError_ / n, comHeightError_ / n,
                vb.x(), vb.y(), vb.z(), v0.x(), v0.y(), v0.z(), vc.x(), vc.y(), vc.z(),
                pr.x(), pr.y(), pr.z(), vr.x(), vr.y(), vr.z(),
                comHeightBias_ / n, bias.x(), bias.y(), bias.z(),
                100.0 * plannedMatches_ / n, 100.0 * contactMatches_ / n, 100.0 * confirmedMatches_ / n,
                falseContact_, falseConfirmed_, missedContact_, missedConfirmed_);
}

}  // namespace quadruped
