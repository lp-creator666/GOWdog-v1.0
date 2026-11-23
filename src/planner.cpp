#include "planner.hpp"

#include <cmath>

namespace quadruped{
    bool SwingTrajectory::start(const Vec2& start,
                                const Vec2& end,
                                double height,
                                double duration)
    {
        //所有输入必须是有限数
        if(!std::isfinite(start.x()) || !std::isfinite(start.y())||
           !std::isfinite(end.x()) || !std::isfinite(end.y())||
           !std::isfinite(height) ||!std::isfinite(duration)){
            return false;
           }
        // 时长必须为正；抬腿高度不能为负。
        if (duration <= 0.0 || height < 0.0) {
            return false;
           }
        //终点 z 必须和起点相同
        constexpr double kEps = 1e-9;
        if (std::abs(end.y() - start.y()) > kEps) {
            return false;
           }

        // 校验全部通过后再写成员
        start_ = start;
        delta_ = end - start;
        height_ = height;
        duration_ = duration;
        active_ = true;
        return true;
    }


    bool SwingTrajectory::sample(double t,Vec2& foot,Vec2& foot_vel) const {
        if(!active_ || !std::isfinite(t)){
            return false;
        }
        if (t<0.0 || t>duration_){
            return false;
        }

        constexpr double kPi = 3.14159265358979323846;
        constexpr double kTwoPi = 2.0*kPi;
        const double s = t/duration_;
        const double angle = kTwoPi*s;
        
        const double x = start_.x() + delta_.x()*(s-std::sin(angle)/kTwoPi);
        const double z = start_.y() + height_ * 0.5 * (1.0 - std::cos(angle));
        const double vx = delta_.x() * (1.0 - std::cos(angle)) / duration_;
        const double vz = height_ * kPi * std::sin(angle) / duration_;

        foot = Vec2(x, z);
        foot_vel = Vec2(vx, vz);
        return true;
    }

    bool SwingTrajectory::done(double t) const {
    return active_ && std::isfinite(t) && t >= duration_;
}

    double SwingTrajectory::duration() const {
        return duration_;
}

}