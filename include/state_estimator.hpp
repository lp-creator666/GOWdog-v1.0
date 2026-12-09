#pragma once

#include "bus.hpp"
#include "imu.hpp"
#include "kinematics.hpp"

#include <optional>

namespace quadruped {

// 所有向量为零位机身系中的相对位置。
struct LegBranchMass {
    Vec3 hip;
    Vec3 kneeFromHip;
    Vec3 thighCenterFromHip;
    Vec3 calfCenterFromKnee;
    double thighMass;
    double calfMass;
};

struct StateEstimatorModel {
    std::array<std::array<LegBranchMass, kDofPerLeg>, kMaxLegs> branches;
    std::array<double, kMaxLegs> footRadius;
    std::array<Vec3, kMaxLegs> footFromRearKnee;
    Vec3 baseCenter;
    double baseMass;
    double totalMass;
    double groundHeight;
};

struct StateEstimate {
    uint64_t stampUs;
    Quat bodyToWorld;
    Vec3 basePosition;  // x、y 从估计启动点积分，z 由平地接触约束得到
    Vec3 baseVelocity;
    Vec3 com;
    Vec3 comVelocity;
    unsigned contact;
    unsigned confirmedContact;  // 连续两个样本为候选，失去候选时立即撤销
    bool heightValid;  // 高度在最近 25 ms 内由至少两条候选支撑腿校正
};

struct StateEstimatorTruth {
    uint64_t stampUs = 0;
    Quat bodyToWorld = Quat::Identity();
    Vec3 basePosition = Vec3::Zero();
    Vec3 baseVelocity = Vec3::Zero();
    Vec3 com = Vec3::Zero();
    Vec3 comVelocity = Vec3::Zero();
    std::array<double, kMaxLegs> normalForce{};
};

class StateEstimator {
public:
    StateEstimator(const RobotConfig& cfg, const StateEstimatorModel& model);
    std::optional<StateEstimate> update(const ImuSample& imu, const JointSample& joints,
                                        unsigned planned, const std::array<double, kMaxLegs>& weights);

private:
    struct FootKinematics {
        Vec3 center;
        Vec3 heightReference;
        double calfAngle;
    };
    bool bodyKinematics(const std::array<Vec2, kMaxLegs>& angles, Vec3& center,
                        std::array<FootKinematics, kMaxLegs>& feet) const;

    StateEstimatorModel model_;
    std::array<LegConfig, kMaxLegs> config_;
    std::array<Leg, kMaxLegs> legs_;
    std::array<std::array<Vec2, kDofPerLeg>, kMaxLegs> closedZero_;
    uint64_t lastStampUs_ = 0;
    uint64_t lastHeightStampUs_ = 0;
    unsigned lastContact_ = 0;
    Vec3 position_ = Vec3::Zero();
    Vec3 velocity_ = Vec3::Zero();
    Vec3 previousAcceleration_ = Vec3::Zero();
};

class StateShadowComparison {
public:
    void record(const StateEstimate& estimate, const StateEstimatorTruth& truth, unsigned planned);
    void skip() { ++skipped_; }
    void print() const;
    bool hasSamples() const { return samples_ != 0; }

private:
    uint64_t samples_ = 0, skipped_ = 0;
    uint64_t plannedMatches_ = 0, contactMatches_ = 0, confirmedMatches_ = 0;
    unsigned falseContact_ = 0, falseConfirmed_ = 0, missedContact_ = 0, missedConfirmed_ = 0;
    double maxAttitudeDeg_ = 0.0;
    double baseHeightError_ = 0.0, comHeightError_ = 0.0, comHeightBias_ = 0.0;
    Vec3 baseVelocityError_ = Vec3::Zero(), comVelocityError_ = Vec3::Zero();
    Vec3 comVelocityBias_ = Vec3::Zero();
    Vec3 comWithoutOffsetError_ = Vec3::Zero(), modelVelocityError_ = Vec3::Zero();
    Vec3 modelPositionError_ = Vec3::Zero();
};

}  // namespace quadruped
