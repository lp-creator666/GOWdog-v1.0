#pragma once

#include "types.hpp"

namespace quadruped {

// 单次摆线轨迹：水平平滑前迈，竖直先抬后落
class SwingTrajectory {
public:
    bool start(const Vec2& start, const Vec2& end, double height, double duration);
    bool sample(double t, Vec2& foot, Vec2& vel) const;
    bool done(double t) const { return duration_ > 0.0 && t >= duration_; }
    double duration() const { return duration_; }

private:
    Vec2 start_ = Vec2::Zero();
    Vec2 delta_ = Vec2::Zero();
    double height_ = 0.0;
    double duration_ = 0.0;
};

}  // namespace quadruped
