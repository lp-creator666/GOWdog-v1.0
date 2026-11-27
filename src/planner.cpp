#include "planner.hpp"

#include <algorithm>
#include <cmath>

namespace quadruped {

bool SwingTrajectory::start(const Vec2& start, const Vec2& end,
                            double height, double duration) {
    if (!start.allFinite() || !end.allFinite() || duration <= 0.0 || height < 0.0) {
        return false;
    }
    start_ = start;
    delta_ = end - start;
    height_ = height;
    duration_ = duration;
    return true;
}

bool SwingTrajectory::sample(double t, Vec2& foot, Vec2& vel) const {
    if (duration_ <= 0.0 || !std::isfinite(t) || t < 0.0) return false;

    t = std::min(t, duration_);

    constexpr double kPi = 3.14159265358979323846;
    constexpr double kTwoPi = 2.0 * kPi;

    const double s = t / duration_;
    const double angle = kTwoPi * s;
    const double cycloid = s - std::sin(angle) / kTwoPi;
    const double dcycloid = (1.0 - std::cos(angle)) / duration_;

    foot.x() = start_.x() + delta_.x() * cycloid;
    foot.y() = start_.y() + delta_.y() * cycloid +
               height_ * 0.5 * (1.0 - std::cos(angle));

    vel.x() = delta_.x() * dcycloid;
    vel.y() = delta_.y() * dcycloid +
              height_ * kPi * std::sin(angle) / duration_;
    return true;
}

}  // namespace quadruped
