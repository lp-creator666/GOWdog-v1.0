#pragma once

#include "bus.hpp"
#include "mpc.hpp"

#include <condition_variable>
#include <exception>
#include <mutex>
#include <thread>

namespace quadruped::mpc {

struct TrotFootPreview {
    double phase = 0.0;
    Vec3 landingOffsetBody = Vec3::Zero();
    Mat2 currentJ = Mat2::Zero();
    Mat2 landingJ = Mat2::Zero();
};

struct TrotPlan {
    uint64_t stampUs;
    unsigned support;
    Force firstForce;
};

struct TrotCommand {
    unsigned support;
    std::array<Vec2, kMaxLegs> torque;
    double blend;
};

// 每个控制拍用当前观测检查后台解，影子模式和闭环共用。
class TrotHandoff {
public:
    static constexpr double kTorqueLimit = 4.0;
    std::optional<TrotCommand> update(const std::optional<TrotPlan>& plan, const StandObservation* obs,
                                      unsigned planned, const std::array<Mat2, kMaxLegs>& jacobians,
                                      unsigned validJacobians);
    void print(bool closedLoop) const;
    bool hasAccepted() const { return accepted_ > 0; }

private:
    std::nullopt_t reject(uint64_t& count);

    unsigned support_ = 0;
    uint64_t contactSinceUs_ = 0;
    uint64_t accepted_ = 0, full_ = 0;
    uint64_t unavailable_ = 0, expired_ = 0, contactChanged_ = 0, torqueLimit_ = 0;
    uint64_t maxAgeUs_ = 0;
    double blend_ = 0.0;
};

class TrotShadow {
public:
    static constexpr uint64_t kSolvePeriodUs = 20000;
    static constexpr double kDt = kSolvePeriodUs * 1e-6;
    std::optional<TrotPlan> sample(const StandObservation& obs, const RobotConfig& cfg,
                                   const std::array<TrotFootPreview, kMaxLegs>& feet);
    void print(uint64_t invalid, uint64_t dropped) const;
    bool hasSolution() const { return solved_ > 0; }

private:
    std::optional<double> heightRef_;
    uint64_t solved_ = 0;
    uint64_t failed_ = 0;
    uint64_t skipped_ = 0;
    uint64_t missingContact_ = 0;
    uint64_t twoFootSolutions_ = 0;
    uint64_t nearLimit_ = 0;
    uint64_t plannedLandings_ = 0;
    unsigned lastPlan_ = 0, lastMeasured_ = 0, lastUsed_ = 0;
    double absentForceMax_ = 0.0;
    double twoFootFzMin_ = 0.0, twoFootFzMax_ = 0.0;
    double twoFootTorqueMax_ = 0.0;
    double firstTorqueMax_ = 0.0;
    double horizonTorqueMax_ = 0.0;
    double maxSolveMs_ = 0.0;
};

// MuJoCo 观测由主线程读取，后台线程只处理数值快照。
class TrotShadowWorker {
public:
    explicit TrotShadowWorker(const RobotConfig& cfg);
    ~TrotShadowWorker();
    void submit(const StandObservation& observation, const std::array<TrotFootPreview, kMaxLegs>& feet);
    void skip();
    std::optional<TrotPlan> latestPlan() const;
    void print() const;
    bool finish();

private:
    struct Sample {
        StandObservation observation;
        std::array<TrotFootPreview, kMaxLegs> feet;
    };

    void run();
    void join();

    const RobotConfig& cfg_;
    mutable std::mutex mutex_;
    std::condition_variable wake_;
    std::optional<Sample> pending_;
    TrotShadow latest_;
    std::optional<TrotPlan> plan_;
    std::exception_ptr error_;
    uint64_t skipped_ = 0;
    uint64_t dropped_ = 0;
    bool stopping_ = false;
    std::thread thread_;
};

}  // namespace quadruped::mpc
