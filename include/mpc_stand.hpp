#pragma once

#include "bus.hpp"
#include "mpc.hpp"

namespace quadruped::mpc {

struct StandStats {
    uint64_t solves = 0;
    uint64_t solveFailures = 0;
    uint64_t activeCycles = 0;
    uint64_t fallbackCycles = 0;
    double maxSolveMs = 0.0;
};

class StandController {
public:
    explicit StandController(double mass) : mass_(mass) {}

    bool step(const StandObservation& obs, const std::array<Mat2, kMaxLegs>& jacobians,
              bool jacobiansValid, std::array<Vec2, kMaxLegs>& torque);
    const StandStats& stats() const { return stats_; }

private:
    void clearCommand();
    bool update(const StandObservation& obs, const std::array<Mat2, kMaxLegs>& jacobians,
                std::array<Vec2, kMaxLegs>& torque);

    double mass_;
    double heightTrim_ = 0.0;
    uint64_t nextSolveUs_ = 0;
    std::optional<State> target_;
    std::optional<Force> forces_;
    StandStats stats_;
};

}  // namespace quadruped::mpc
