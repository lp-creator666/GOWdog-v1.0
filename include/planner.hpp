#pragma once

#include "types.hpp"

namespace quadruped{
    class SwingTrajectory
    {
    private:
        Vec2 start_ = Vec2::Zero();
        Vec2 delta_ = Vec2::Zero();
        double height_ = 0.0;
        double duration_ = 0.0;
        bool active_ = false;
    public:
        bool start(const Vec2& start,
                   const Vec2& end,
                   double height,
                   double duration);

        bool sample(double t,Vec2& foot,Vec2& foot_vel) const;
        bool done(double t) const;
        double duration() const;
    };
    
}