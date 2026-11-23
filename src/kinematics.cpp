#include "kinematics.hpp"
#include <cmath>

namespace quadruped {
namespace {

Vec2 u(double a){
    return Vec2(std::cos(a),std::sin(a));
}

Vec2 perp(const Vec2&e){
    return Vec2(-e.y(),e.x());
}

constexpr double kTwoPi = 6.283185307179586476925286766559;

//---------------双圆求交解析求解器---------------
bool circleIntersect(const Vec2& a,double ra,
                     const Vec2& b,double rb,
                     int branch,Vec2& out){
                        if(branch != 1 && branch != -1) return false;

                        const Vec2 d = b-a;
                        const double D = d.norm();
                        if(!(D>1e-12)) return false;
                        if(D>ra+rb || D<std::abs(ra-rb)) return false;

                        const Vec2 e = d/D;
                        const Vec2 n = perp(e);

                        const double x = (ra*ra - rb*rb + D*D)/(2.0*D);
                        const double h2 = ra*ra - x*x;
                        if(h2<0.0) return false;

                        out = a + x*e + branch*std::sqrt(h2)*n;
                        return true;
                     }

}  // namespace

LegKinematics::LegKinematics(const LegConfig& config) : cfg_(config) {}
const LegConfig& LegKinematics::config() const { return cfg_; }

//----------------------FK解算-----------------------
bool LegKinematics::fk(const Vec2& q, LegKinematicsState& out) const {
    out = LegKinematicsState{};//重置输出结构体

    if(!q.allFinite()) return false;
    if(!(cfg_.L1>0.0) || !(cfg_.L2>0.0) || !(cfg_.Lf>0.0)){
        return false;
    }
    if(cfg_.fk_branch != 1 && cfg_.fk_branch != -1) return false;

    //电机转动方向
    const double s0 = static_cast<double>(cfg_.axis_sign[0]);
    const double s1 = static_cast<double>(cfg_.axis_sign[1]);

    //零位偏置角
    const double th0 = cfg_.alpha_rad[0] - s0 * q[0];
    const double th1 = cfg_.alpha_rad[1] - s1 * q[1];

    //通过方向向量，半径L1,求肘关节坐标
    const Vec2 H(0.0,0.0);
    const Vec2 K0 = H + cfg_.L1 * u(th0);
    const Vec2 K1 = H + cfg_.L1 * u(th1);


    Vec2 C;
    if(!circleIntersect(K0,cfg_.L2,K1,cfg_.L2,cfg_.fk_branch,C)){
        return false;
    }

    const Vec2 r0 = C - K0;
    const Vec2 r1 = C - K1;

    const double psi0 = std::atan2(r0.y(),r0.x());
    const double psi1 = std::atan2(r1.y(),r1.x());

    out.passive_q[0] = s0*(cfg_.beta_rad[0] - psi0) - q[0];
    out.passive_q[1] = s1*(cfg_.beta_rad[1] - psi1) - q[1];

    const double delta = cfg_.gamma_rad - cfg_.beta_rad[0];
    //计算足端连杆相对小腿轴线的固定夹角
    /*cfg_.beta_rad[0]：标定零位时，K0 -> C 向量在平面坐标系里的绝对极角。
      cfg_.gamma_rad：标定零位时，K0 -> foot 向量在平面坐标系里的绝对极角。*/

    out.knee = C;
    out.foot = K0 + cfg_.Lf*u(psi0+delta);//足端平面坐标
    out.valid = true;
    return true;


}

//-------------------------IK解算----------------------
bool LegKinematics::ik(const Vec2& foot, Vec2& q) const {
    if(!foot.allFinite()) return false;
    if(!(cfg_.L1 > 0.0) || !(cfg_.L2>0.0) || !(cfg_.Lf>0.0)){
        return false;
    }

    const Vec2 H(0.0,0.0);
    const double delta = cfg_.gamma_rad - cfg_.beta_rad[0];

    Vec2 K0;
    if(!circleIntersect(H, cfg_.L1 , foot , cfg_.Lf , cfg_.ik_branch[0] ,K0)){
        return false;
    }

    //反推后小腿极角与远端闭环铰链
    const double phi = std::atan2(foot.y() - K0.y(),foot.x() - K0.x());
    const double psi0 = phi - delta;
    const Vec2 C = K0 + cfg_.L2 * u(psi0);


    Vec2 K1;
    if(!circleIntersect(H, cfg_.L1 , C , cfg_.L2 , cfg_.ik_branch[1] ,K1)){
        return false;
    }

    //由几何绝对极角反解电机控制角 q
    constexpr double kPi = 3.14159265358979323846;

    const double theta0 = std::atan2(K0.y(),K0.x());//两根主动大腿当前的绝对极角
    const double theta1 = std::atan2(K1.y(),K1.x());
    const double s0 = static_cast<double>(cfg_.axis_sign[0]);
    const double s1 = static_cast<double>(cfg_.axis_sign[1]);

    const double q0 = std::remainder(s0*(cfg_.alpha_rad[0] - theta0), 2.0*kPi);
    const double q1 = std::remainder(s1*(cfg_.alpha_rad[1] - theta1), 2.0*kPi);

    q = Vec2(q0,q1);//将两轴电机角度打包写入输出参数 q 并返回 true
    return true;
}

//---------------------雅克比矩阵-----------------------
bool LegKinematics::jacobian(const Vec2& q, Mat2& out) const {
    out.setZero();
    if(!inLimits(q)) return false;
    LegKinematicsState s;
    if(!fk(q,s)) return false;

    const double s0 = static_cast<double>(cfg_.axis_sign[0]);
    const double s1 = static_cast<double>(cfg_.axis_sign[1]);
    const double th0 = cfg_.alpha_rad[0] - s0 * q[0];
    const double th1 = cfg_.alpha_rad[1] - s1 * q[1];

    const Vec2 u0 = u(th0);
    const Vec2 u1 = u(th1);
    const Vec2 K0 = cfg_.L1*u0;
    const Vec2 K1 = cfg_.L1*u1;

    const Vec2 C = s.knee;
    const Vec2 r0 = C - K0;
    const Vec2 r1 = C - K1;

    //奇异点检测
    const double det = r0.x()*r1.y() - r0.y()*r1.x();
    if(!(std::abs(det)>1e-9)) return false;
    //足端向量
    const Vec2 uf = u(std::atan2(s.foot.y() - K0.y(),s.foot.x() - K0.x()));
    
    //肘关节坐标对各自电机角的偏导数
    const Vec2 dK0 = -s0 * cfg_.L1 * perp(u0);
    const Vec2 dK1 = -s1 * cfg_.L1 * perp(u1);

    //闭环约束线性求解
    auto solve_dc = [&](double b0,double b1,Vec2& dc){
        dc.x() = (b0 * r1.y() - r0.y() * b1) / det;
        dc.y() = (r0.x() * b1 - b0 * r1.x()) / det;
    };

    Vec2 dc;

    //q0列
   solve_dc(r0.dot(dK0), 0.0, dc);
   const double dpsi_q0 =(r0.x() * dc.y() - r0.y() * dc.x() - (r0.x() * dK0.y() - r0.y() * dK0.x())) /(cfg_.L2 * cfg_.L2);
   out.col(0) = dK0 + cfg_.Lf * dpsi_q0 * perp(uf);

   // q1 列
    solve_dc(0.0, r1.dot(dK1), dc);
    const double dpsi_q1 = (r0.x() * dc.y() - r0.y() * dc.x()) / (cfg_.L2 * cfg_.L2);
    out.col(1) = cfg_.Lf * dpsi_q1 * perp(uf);

    return true;
}

//--------------软件限位范围检查------------------
bool LegKinematics::inLimits(const Vec2& q) const {
    if (!q.allFinite()) return false;
    return q[0] >= cfg_.q_min_rad[0] && q[0] <= cfg_.q_max_rad[0] &&
           q[1] >= cfg_.q_min_rad[1] && q[1] <= cfg_.q_max_rad[1];
}

//---------------------Leg 转子/关节映射-----------------------

//校验
Leg::Leg(const LegConfig& config,
         const MotorConfig& rear,
         const MotorConfig& front)
    : cfg_(config), motors_{rear, front}, kin_(config) {
    if (rear.leg != config.id || front.leg != config.id) {
        throw ConfigError("Leg: motor leg does not match leg config");
    }
    if (rear.branch != 0 || front.branch != 1) {
        throw ConfigError("Leg: motors must be branch 0/1");
    }
    for (const MotorConfig& m : motors_) {
        if (m.sign != 1 && m.sign != -1) {
            throw ConfigError("Leg: motor sign must be +1 or -1");
        }
        if (!(m.gear > 0.0) || !std::isfinite(m.gear)) {
            throw ConfigError("Leg: motor gear must be finite and > 0");
        }
        if (!std::isfinite(m.zero)) {
            throw ConfigError("Leg: motor zero must be finite");
        }
    }
}
const LegConfig& Leg::config() const { return cfg_; }

const LegKinematics& Leg::kinematics() const { return kin_; }

const MotorConfig& Leg::motor(int branch) const {
    if (branch != 0 && branch != 1) {
        throw std::out_of_range("Leg::motor: branch must be 0/1");
    }
    return motors_[branch];
}

//单次采样转子/关节换算
double Leg::rotorFromJoint(int branch, double q_joint) const {
    const MotorConfig& m = motor(branch);
    return m.zero + static_cast<double>(m.sign) * m.gear * q_joint;
}

double Leg::jointFromRotor(int branch, double q_rotor) const {
    const MotorConfig& m = motor(branch);
    const double d = std::remainder(q_rotor - m.zero, kTwoPi);
    return static_cast<double>(m.sign) * d / m.gear;
}


//多圈编码器相位展开器
double Leg::unwrap(int branch, double q_rotor) {
    const MotorConfig& m = motor(branch);
    double& u = rotor_unwrapped_[branch];

    if (!rotor_have_last_[branch]) {
        // 第一次采样：取离 zero 最近的那个等价角。单圈编码器超过
        // 半圈（2π/gear）的绝对位置歧义必须靠回零/标定解决。
        u = m.zero + std::remainder(q_rotor - m.zero, kTwoPi);
        rotor_have_last_[branch] = true;
    } else {
        u += std::remainder(q_rotor - u, kTwoPi);
    }
    return u;
}

//实时状态解算
bool Leg::update(const std::array<MotorFeedback, 2>& fb, LegState& out) {
    out = LegState{};

    for (const MotorFeedback& f : fb) {
        if (!f.valid || !std::isfinite(f.q) || !std::isfinite(f.dq) ||
            !std::isfinite(f.tau)) {
            return false;
        }
    }

    // 减速器：q/dq 在转子侧是关节侧的 sign*gear 倍；力矩功率守恒，
    // 关节侧 = sign*gear*转子侧，不能与 q/dq 用同一个方向。
    for (int i = 0; i < 2; ++i) {
        const MotorConfig& m = motors_[i];
        const double rotor = unwrap(i, fb[i].q);
        out.joint.q[i] = static_cast<double>(m.sign) * (rotor - m.zero) / m.gear;
        out.joint.dq[i] = static_cast<double>(m.sign) * fb[i].dq / m.gear;
        out.joint.tau[i] = static_cast<double>(m.sign) * fb[i].tau * m.gear;
    }

    LegKinematicsState s;
    if (!kin_.fk(out.joint.q, s)) {
        return false;
    }

    out.foot = s.foot;
    out.contact = false;
    out.valid = true;

    Mat2 J;
    if (kin_.jacobian(out.joint.q, J)) {
        out.foot_vel = J * out.joint.dq;
    }
    return true;
}

//关节指令下发，写目标位置 q、目标速度 dq 和前馈力矩 tau
void Leg::toMotor(const JointCommand& cmd,
                  std::array<MotorCommand, 2>& out) const {
    for (int i = 0; i < 2; ++i) {
        const MotorConfig& m = motors_[i];
        out[i].q = static_cast<float>(rotorFromJoint(i, cmd.q_des[i]));
        out[i].dq = static_cast<float>(
            static_cast<double>(m.sign) * m.gear * cmd.dq_des[i]);
        out[i].tau = static_cast<float>(
            static_cast<double>(m.sign) * cmd.tau_ff[i] / m.gear);
        // 前馈 tau_ff 是关节侧；转子侧 = sign*tau_joint/gear。
        // out[i].kp/kd 由上层决定，这里不覆盖。
    }
}

void Leg::reset() {
    rotor_unwrapped_ = {0.0, 0.0};
    rotor_have_last_ = {false, false};
}

void Leg::setJointReference(const Vec2& q) {
    if (!q.allFinite()) {
        throw ConfigError("Leg::setJointReference: q must be finite");
    }
    for (int i = 0; i < 2; ++i) {
        rotor_unwrapped_[i] = rotorFromJoint(i, q[i]);
        rotor_have_last_[i] = true;
    }
}

bool Leg::zeroValid() const {
    return motors_[0].zero_valid && motors_[1].zero_valid;
}

bool Leg::limitsValid() const { return cfg_.limits_valid; }

}  // namespace quadruped
