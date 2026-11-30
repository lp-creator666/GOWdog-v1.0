#include "kinematics.hpp"

#include <algorithm>
#include <cmath>

namespace quadruped {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;

Vec2 unit(double a) { return {std::cos(a), std::sin(a)}; }
Vec2 perp(const Vec2& v) { return {-v.y(), v.x()}; }

// 双圆求交（用于五连杆正逆解）
bool intersectCircles(const Vec2& a, double ra,
                      const Vec2& b, double rb,
                      int branch, Vec2& out) {
    const Vec2 d = b - a;
    const double D = d.norm();
    if (!(D > 1e-12) || D > ra + rb || D < std::abs(ra - rb)) return false;

    const Vec2 e = d / D;
    const double x = (ra * ra - rb * rb + D * D) / (2.0 * D);
    const double h2 = ra * ra - x * x;
    if (h2 < 0.0) return false;

    out = a + x * e + branch * std::sqrt(h2) * perp(e);
    return true;
}

}  // namespace

Leg::Leg(const LegConfig& cfg, const MotorConfig& rear, const MotorConfig& front)
    : cfg_(cfg), m_{rear, front} {}

// 正运动学：输入关节角 q，输出足端坐标 foot（可选输出膝关节 C）
bool Leg::fk(const Vec2& q, Vec2& foot, Vec2* knee) const {
    if (!q.allFinite()) return false;

    const double th0 = cfg_.alpha_rad[0] - cfg_.axis_sign[0] * q[0];
    const double th1 = cfg_.alpha_rad[1] - cfg_.axis_sign[1] * q[1];
    const Vec2 K0 = cfg_.L1 * unit(th0);
    const Vec2 K1 = cfg_.L1 * unit(th1);

    Vec2 C;
    if (!intersectCircles(K0, cfg_.L2, K1, cfg_.L2, cfg_.fk_branch, C)) return false;

    const double psi0 = std::atan2(C.y() - K0.y(), C.x() - K0.x());
    const double delta = cfg_.gamma_rad - cfg_.beta_rad[0];

    foot = K0 + cfg_.Lf * unit(psi0 + delta);
    if (knee) *knee = C;
    return true;
}

// 逆运动学：输入足端目标坐标 foot，反解关节角 q
bool Leg::ik(const Vec2& foot, Vec2& q) const {
    if (!foot.allFinite()) return false;

    const double delta = cfg_.gamma_rad - cfg_.beta_rad[0];

    Vec2 K0;
    if (!intersectCircles(Vec2::Zero(), cfg_.L1, foot, cfg_.Lf, cfg_.ik_branch[0], K0)) {
        return false;
    }

    const double phi = std::atan2(foot.y() - K0.y(), foot.x() - K0.x());
    const Vec2 C = K0 + cfg_.L2 * unit(phi - delta);

    Vec2 K1;
    if (!intersectCircles(Vec2::Zero(), cfg_.L1, C, cfg_.L2, cfg_.ik_branch[1], K1)) {
        return false;
    }

    const double th0 = std::atan2(K0.y(), K0.x());
    const double th1 = std::atan2(K1.y(), K1.x());
    q[0] = std::remainder(cfg_.axis_sign[0] * (cfg_.alpha_rad[0] - th0), kTwoPi);
    q[1] = std::remainder(cfg_.axis_sign[1] * (cfg_.alpha_rad[1] - th1), kTwoPi);
    return true;
}

// 解析雅可比矩阵：v_foot = J * dq
bool Leg::jacobian(const Vec2& q, Mat2& J) const {
    J.setZero();
    Vec2 foot, C;
    if (!fk(q, foot, &C)) return false;

    const double s0 = cfg_.axis_sign[0];
    const double s1 = cfg_.axis_sign[1];
    const Vec2 u0 = unit(cfg_.alpha_rad[0] - s0 * q[0]);
    const Vec2 u1 = unit(cfg_.alpha_rad[1] - s1 * q[1]);
    const Vec2 K0 = cfg_.L1 * u0;
    const Vec2 K1 = cfg_.L1 * u1;

    const Vec2 r0 = C - K0;
    const Vec2 r1 = C - K1;
    const double det = r0.x() * r1.y() - r0.y() * r1.x();
    if (!(std::abs(det) > 1e-9)) return false;

    const Vec2 uf = unit(std::atan2(foot.y() - K0.y(), foot.x() - K0.x()));
    const Vec2 dK0 = -s0 * cfg_.L1 * perp(u0);
    const Vec2 dK1 = -s1 * cfg_.L1 * perp(u1);

    auto solveDc = [&](double b0, double b1) -> Vec2 {
        return {(b0 * r1.y() - r0.y() * b1) / det,
                (r0.x() * b1 - b0 * r1.x()) / det};
    };

    const double L2_sq = cfg_.L2 * cfg_.L2;

    const Vec2 dc0 = solveDc(r0.dot(dK0), 0.0);
    const double dpsi0 = (r0.x() * dc0.y() - r0.y() * dc0.x() -
                          (r0.x() * dK0.y() - r0.y() * dK0.x())) / L2_sq;
    J.col(0) = dK0 + cfg_.Lf * dpsi0 * perp(uf);

    const Vec2 dc1 = solveDc(0.0, r1.dot(dK1));
    const double dpsi1 = (r0.x() * dc1.y() - r0.y() * dc1.x()) / L2_sq;
    J.col(1) = cfg_.Lf * dpsi1 * perp(uf);

    return true;
}

Vec2 Leg::clampJoint(const Vec2& q) const {
    return {std::clamp(q[0], cfg_.q_min_rad[0], cfg_.q_max_rad[0]),
            std::clamp(q[1], cfg_.q_min_rad[1], cfg_.q_max_rad[1])};
}

// 单圈编码器多圈相位展开
double Leg::unwrap(int i, double q_rotor) {
    if (!inited_[i]) {
        last_rotor_[i] = m_[i].zero + std::remainder(q_rotor - m_[i].zero, kTwoPi);
        inited_[i] = true;
    } else {
        last_rotor_[i] += std::remainder(q_rotor - last_rotor_[i], kTwoPi);
    }
    return last_rotor_[i];
}

// 电机反馈 -> 关节角、足端坐标与速度
bool Leg::update(const std::array<MotorFeedback, 2>& fb, LegState& out) {
    out = LegState{};
    if (!fb[0].valid || !fb[1].valid ||
        !std::isfinite(fb[0].q) || !std::isfinite(fb[1].q)) {
        return false;
    }

    for (int i = 0; i < 2; ++i) {
        const double rotor = unwrap(i, fb[i].q);
        out.joint.q[i] = m_[i].sign * (rotor - m_[i].zero) / m_[i].gear;
        out.joint.dq[i] = m_[i].sign * fb[i].dq / m_[i].gear;
        out.joint.tau[i] = m_[i].sign * fb[i].tau * m_[i].gear;
    }

    if (!fk(out.joint.q, out.foot)) return false;
    out.valid = true;

    out.jac_valid = jacobian(out.joint.q, out.J);
    if (out.jac_valid) {
        out.foot_vel = out.J * out.joint.dq;
    }

    return true;
}

// 关节指令 -> 转子侧电机指令
void Leg::toMotor(const JointCommand& cmd, std::array<MotorCommand, 2>& out) const {
    for (int i = 0; i < 2; ++i) {
        out[i].q = static_cast<float>(m_[i].zero + m_[i].sign * m_[i].gear * cmd.q_des[i]);
        out[i].dq = static_cast<float>(m_[i].sign * m_[i].gear * cmd.dq_des[i]);
        out[i].tau = static_cast<float>(m_[i].sign * cmd.tau_ff[i] / m_[i].gear);
    }
}

bool Leg::inLimits(const Vec2& q) const {
    return q[0] >= cfg_.q_min_rad[0] && q[0] <= cfg_.q_max_rad[0] &&
           q[1] >= cfg_.q_min_rad[1] && q[1] <= cfg_.q_max_rad[1];
}

void Leg::reset() {
    last_rotor_ = {0.0, 0.0};
    inited_ = {false, false};
}

void Leg::setRef(const Vec2& q) {
    for (int i = 0; i < 2; ++i) {
        last_rotor_[i] = m_[i].zero + m_[i].sign * m_[i].gear * q[i];
        inited_[i] = true;
    }
}


}  // namespace quadruped
