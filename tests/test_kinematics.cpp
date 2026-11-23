#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <limits>
#include <string>

#include "config.hpp"
#include "kinematics.hpp"
#include "planner.hpp"

namespace {

constexpr double kPi = 3.14159265358979323846;

const quadruped::LegConfig& flConfig() {
    static const quadruped::LegConfig cfg = [] {
        const auto robot = quadruped::loadConfig(
            std::string(QUADRUPED_SOURCE_DIR) + "/config/robot.yaml");
        return robot.legs[quadruped::legIndex(quadruped::LegId::FL)];
    }();
    return cfg;
}

const std::array<quadruped::MotorConfig, 2>& flMotors() {
    static const auto motors = [] {
        const auto robot = quadruped::loadConfig(
            std::string(QUADRUPED_SOURCE_DIR) + "/config/robot.yaml");
        return std::array<quadruped::MotorConfig, 2>{
            robot.motors[robot.bench.motor_slots[0]],
            robot.motors[robot.bench.motor_slots[1]]};
    }();
    return motors;
}

}  // namespace

TEST(Kinematics, Skeleton) { EXPECT_TRUE(true); }

TEST(Kinematics, FlGeometry) {
    const auto& fl = flConfig();

    EXPECT_EQ(fl.id, quadruped::LegId::FL);
    EXPECT_NEAR(fl.L1, 0.135, 1e-12);
    EXPECT_NEAR(fl.L2, 0.260, 1e-12);
    EXPECT_NEAR(fl.Lf, 0.27841, 1e-12);
    EXPECT_NEAR(fl.alpha_rad[0], 3.105 * kPi / 180.0, 1e-12);
    EXPECT_NEAR(fl.alpha_rad[1], 166.749 * kPi / 180.0, 1e-12);
    EXPECT_NEAR(fl.beta_rad[0], -126.000 * kPi / 180.0, 1e-12);
    EXPECT_NEAR(fl.beta_rad[1], -64.145 * kPi / 180.0, 1e-12);
    EXPECT_NEAR(fl.gamma_rad, -123.342 * kPi / 180.0, 1e-12);
    EXPECT_EQ(fl.axis_sign[0], 1);
    EXPECT_EQ(fl.axis_sign[1], 1);
    EXPECT_EQ(fl.fk_branch, 1);
    EXPECT_EQ(fl.ik_branch[0], 1);
    EXPECT_EQ(fl.ik_branch[1], -1);
    EXPECT_FALSE(fl.limits_valid);

    quadruped::LegKinematics leg(fl);
    EXPECT_NEAR(leg.config().L1, fl.L1, 1e-12);

    const quadruped::Vec2 mid =
        0.5 * (quadruped::Vec2(fl.q_min_rad[0], fl.q_min_rad[1]) +
               quadruped::Vec2(fl.q_max_rad[0], fl.q_max_rad[1]));
    EXPECT_TRUE(leg.inLimits(mid));
    EXPECT_FALSE(leg.inLimits(
        quadruped::Vec2(fl.q_max_rad[0] + 0.1, mid[1])));
    EXPECT_FALSE(leg.inLimits(
        quadruped::Vec2(mid[0], fl.q_min_rad[1] - 0.1)));

    quadruped::Vec2 nan = mid;
    nan[0] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(leg.inLimits(nan));
}

TEST(Kinematics, FkFlZero) {
    const auto& fl = flConfig();
    quadruped::LegKinematics leg(fl);
    quadruped::LegKinematicsState s;

    // 新零点：q=0 = 真机 CAD 装配姿态（true-mjcf q=0）。
    // 期望值 = 真机几何：踝 (0.21710,-0.20123) - 髋 (0.23513,0.0018)、
    // 足垫中心 (0.21690,-0.223473) - 髋。
    const quadruped::Vec2 q(0.0, 0.0);
    ASSERT_TRUE(leg.fk(q, s));
    EXPECT_TRUE(s.valid);

    // YAML 的 alpha/beta/gamma 只有 3 位小数，先按 1e-5 核；
    // 参数精确化后再收紧。
    EXPECT_NEAR(s.knee.x(), -0.018024, 1e-5);
    EXPECT_NEAR(s.knee.y(), -0.203031, 1e-5);
    EXPECT_NEAR(s.foot.x(), -0.018224, 1e-5);
    EXPECT_NEAR(s.foot.y(), -0.225272, 1e-5);
    EXPECT_NEAR(s.passive_q[0], 0.0, 1e-3);
    EXPECT_NEAR(s.passive_q[1], 0.0, 1e-3);
}

TEST(Kinematics, IkFlZero) {
    const auto& fl = flConfig();
    quadruped::LegKinematics leg(fl);

    quadruped::Vec2 q;
    const quadruped::Vec2 foot(-0.018224, -0.225272);

    ASSERT_TRUE(leg.ik(foot, q));
    EXPECT_NEAR(q.x(), 0.0, 1e-4);
    EXPECT_NEAR(q.y(), 0.0, 1e-4);
}

TEST(Kinematics, IkFlRoundTrip) {
    const auto& fl = flConfig();
    quadruped::LegKinematics leg(fl);

    int tested = 0;
    for (int i = 0; i < 5; ++i) {
        const double q0 = fl.q_min_rad[0] +
            (fl.q_max_rad[0] - fl.q_min_rad[0]) * i / 4.0;
        for (int j = 0; j < 5; ++j) {
            const double q1 = fl.q_min_rad[1] +
                (fl.q_max_rad[1] - fl.q_min_rad[1]) * j / 4.0;
            const quadruped::Vec2 q(q0, q1);

            quadruped::LegKinematicsState s;
            if (!leg.fk(q, s)) continue;
            ++tested;

            quadruped::Vec2 q2;
            ASSERT_TRUE(leg.ik(s.foot, q2));

            quadruped::LegKinematicsState s2;
            ASSERT_TRUE(leg.fk(q2, s2));

            EXPECT_NEAR(s2.foot.x(), s.foot.x(), 1e-9);
            EXPECT_NEAR(s2.foot.y(), s.foot.y(), 1e-9);

            EXPECT_NEAR(std::remainder(q2.x() - q.x(), 2.0 * kPi),
                        0.0, 1e-9);
            EXPECT_NEAR(std::remainder(q2.y() - q.y(), 2.0 * kPi),
                        0.0, 1e-9);
        }
    }
    EXPECT_GT(tested, 0);
}

TEST(Kinematics, IkFlUnreachable) {
    const auto& fl = flConfig();
    quadruped::LegKinematics leg(fl);

    quadruped::Vec2 q(1.23, 4.56);
    const quadruped::Vec2 foot(0.0, -(fl.L1 + fl.Lf + 0.05));

    EXPECT_FALSE(leg.ik(foot, q));

    // 失败时不能修改 q。
    EXPECT_DOUBLE_EQ(q.x(), 1.23);
    EXPECT_DOUBLE_EQ(q.y(), 4.56);
}

TEST(Kinematics, JacobianFlFiniteDifference) {
    const auto& fl = flConfig();
    quadruped::LegKinematics leg(fl);

    const quadruped::Vec2 mid =
        0.5 * (quadruped::Vec2(fl.q_min_rad[0], fl.q_min_rad[1]) +
               quadruped::Vec2(fl.q_max_rad[0], fl.q_max_rad[1]));

    // 零位和行程中点都核对，避免只在某一个位形上碰巧通过。
    const quadruped::Vec2 qs[] = {
        quadruped::Vec2(0.0, 0.0),   // 装配姿态
        mid,
    };

    const double eps = 1e-6;
    for (const auto& q : qs) {
        quadruped::Mat2 J;
        ASSERT_TRUE(leg.jacobian(q, J));

        for (int i = 0; i < 2; ++i) {
            quadruped::Vec2 qp = q;
            quadruped::Vec2 qm = q;
            qp[i] += eps;
            qm[i] -= eps;

            quadruped::LegKinematicsState sp;
            quadruped::LegKinematicsState sm;
            ASSERT_TRUE(leg.fk(qp, sp));
            ASSERT_TRUE(leg.fk(qm, sm));

            const quadruped::Vec2 fd =
                (sp.foot - sm.foot) / (2.0 * eps);

            EXPECT_NEAR(J(0, i), fd.x(), 1e-6);
            EXPECT_NEAR(J(1, i), fd.y(), 1e-6);
        }
    }
}

TEST(Kinematics, JacobianFlRejectsInvalidQ) {
    const auto& fl = flConfig();
    quadruped::LegKinematics leg(fl);

    const quadruped::Vec2 mid =
        0.5 * (quadruped::Vec2(fl.q_min_rad[0], fl.q_min_rad[1]) +
               quadruped::Vec2(fl.q_max_rad[0], fl.q_max_rad[1]));

    quadruped::Mat2 J;
    J.setConstant(1.0);

    // 超出模型范围：失败且 out 清零。
    quadruped::Vec2 outside = mid;
    outside[0] = fl.q_max_rad[0] + 0.1;
    EXPECT_FALSE(leg.jacobian(outside, J));
    EXPECT_TRUE(J.isZero());

    // NaN：同样失败且 out 清零。
    quadruped::Vec2 nan = mid;
    nan[1] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(leg.jacobian(nan, J));
    EXPECT_TRUE(J.isZero());
}

TEST(Kinematics, LegMappingRoundTrip) {
    const auto& fl = flConfig();
    const auto& motors = flMotors();
    quadruped::Leg leg(fl, motors[0], motors[1]);

    EXPECT_EQ(leg.motor(0).branch, 0);
    EXPECT_EQ(leg.motor(1).branch, 1);
    EXPECT_FALSE(leg.zeroValid());
    EXPECT_FALSE(leg.limitsValid());

    // q 必须落在 ±π/gear 内，否则单圈编码器无法仅靠 zero 区分。
    const double qs[] = {-0.4, -0.1, 0.0, 0.2, 0.45};
    for (int branch = 0; branch < 2; ++branch) {
        for (double q : qs) {
            const double rotor = leg.rotorFromJoint(branch, q);
            EXPECT_NEAR(leg.jointFromRotor(branch, rotor), q, 1e-12);
        }
    }

    EXPECT_NEAR(leg.rotorFromJoint(0, 0.5), 0.5 * motors[0].gear, 1e-12);
    EXPECT_NEAR(leg.rotorFromJoint(1, 0.5), -0.5 * motors[1].gear, 1e-12);
}

TEST(Kinematics, LegRejectsWrongBranchOrder) {
    const auto& fl = flConfig();
    const auto& motors = flMotors();

    EXPECT_THROW((quadruped::Leg(fl, motors[1], motors[0])),
                 quadruped::ConfigError);
}

TEST(Kinematics, LegToMotorPreservesGains) {
    const auto& fl = flConfig();
    const auto& motors = flMotors();
    quadruped::Leg leg(fl, motors[0], motors[1]);

    quadruped::JointCommand cmd;
    cmd.q_des = quadruped::Vec2(-0.4, 0.9);
    cmd.dq_des = quadruped::Vec2(0.3, -0.2);
    cmd.tau_ff = quadruped::Vec2(0.1, 0.2);

    std::array<quadruped::MotorCommand, 2> out{};
    out[0].kp = 1.5f;
    out[0].kd = 0.25f;
    out[1].kp = 2.0f;
    out[1].kd = 0.5f;

    leg.toMotor(cmd, out);

    for (int i = 0; i < 2; ++i) {
        EXPECT_NEAR(out[i].q, leg.rotorFromJoint(i, cmd.q_des[i]), 1e-5);
        EXPECT_NEAR(out[i].dq,
                    motors[i].sign * motors[i].gear * cmd.dq_des[i], 1e-5);
        EXPECT_NEAR(out[i].tau,
                    motors[i].sign * cmd.tau_ff[i] / motors[i].gear, 1e-5);
    }

    // toMotor 只负责 q/dq/tau，kp/kd 不能被它覆盖。
    EXPECT_FLOAT_EQ(out[0].kp, 1.5f);
    EXPECT_FLOAT_EQ(out[0].kd, 0.25f);
    EXPECT_FLOAT_EQ(out[1].kp, 2.0f);
    EXPECT_FLOAT_EQ(out[1].kd, 0.5f);
}

TEST(Kinematics, LegUpdate) {
    const auto& fl = flConfig();
    const auto& motors = flMotors();
    quadruped::Leg leg(fl, motors[0], motors[1]);

    // 该 q 超出 ±π/gear 的“第一次最近 zero”范围，必须先用已知
    // 关节角建立展开参考；真实系统由 --calib/回零完成。
    const quadruped::Vec2 q(-0.5, 0.9);
    leg.setJointReference(q);

    std::array<quadruped::MotorFeedback, 2> fb{};
    for (int i = 0; i < 2; ++i) {
        fb[i].valid = true;
        fb[i].q = static_cast<float>(leg.rotorFromJoint(i, q[i]));
        fb[i].dq = static_cast<float>(
            static_cast<double>(motors[i].sign) * motors[i].gear * 0.5);
        // 反馈 tau 是转子侧：tau_rotor = sign*tau_joint/gear，
        // update 应还原成 0.1 N·m 的关节力矩。
        fb[i].tau = static_cast<float>(
            static_cast<double>(motors[i].sign) * 0.1 / motors[i].gear);
    }

    quadruped::LegState st;
    ASSERT_TRUE(leg.update(fb, st));
    EXPECT_TRUE(st.valid);
    EXPECT_FALSE(st.contact);
    EXPECT_NEAR(st.joint.q[0], q[0], 1e-6);
    EXPECT_NEAR(st.joint.q[1], q[1], 1e-6);
    EXPECT_NEAR(st.joint.dq[0], 0.5, 1e-6);
    EXPECT_NEAR(st.joint.dq[1], 0.5, 1e-6);
    EXPECT_NEAR(st.joint.tau[0], 0.1, 1e-6);
    EXPECT_NEAR(st.joint.tau[1], 0.1, 1e-6);

    quadruped::LegKinematicsState s;
    ASSERT_TRUE(leg.kinematics().fk(q, s));
    EXPECT_NEAR(st.foot.x(), s.foot.x(), 1e-5);
    EXPECT_NEAR(st.foot.y(), s.foot.y(), 1e-5);

    quadruped::Mat2 J;
    ASSERT_TRUE(leg.kinematics().jacobian(q, J));
    const quadruped::Vec2 expected_vel = J * quadruped::Vec2(0.5, 0.5);
    EXPECT_NEAR(st.foot_vel.x(), expected_vel.x(), 1e-5);
    EXPECT_NEAR(st.foot_vel.y(), expected_vel.y(), 1e-5);
}

TEST(Kinematics, LegRejectsInvalidFeedback) {
    const auto& fl = flConfig();
    const auto& motors = flMotors();
    quadruped::Leg leg(fl, motors[0], motors[1]);

    std::array<quadruped::MotorFeedback, 2> fb{};
    fb[0].valid = true;
    fb[1].valid = false;

    quadruped::LegState st;
    EXPECT_FALSE(leg.update(fb, st));
    EXPECT_FALSE(st.valid);

    fb[1].valid = true;
    fb[0].q = std::numeric_limits<float>::quiet_NaN();
    EXPECT_FALSE(leg.update(fb, st));
    EXPECT_FALSE(st.valid);
}

TEST(Planner, SwingEndpointsApexAndVelocity) {
    quadruped::SwingTrajectory swing;

    const quadruped::Vec2 start(-0.0182, -0.2253);
    const quadruped::Vec2 end = start + quadruped::Vec2(0.06, 0.0);
    const double height = 0.045;
    const double duration = 2.8;

    ASSERT_TRUE(swing.start(start, end, height, duration));
    EXPECT_NEAR(swing.duration(), duration, 1e-12);

    quadruped::Vec2 foot;
    quadruped::Vec2 vel;

    // t=0：起点，速度为零。
    ASSERT_TRUE(swing.sample(0.0, foot, vel));
    EXPECT_NEAR(foot.x(), start.x(), 1e-12);
    EXPECT_NEAR(foot.y(), start.y(), 1e-12);
    EXPECT_NEAR(vel.x(), 0.0, 1e-12);
    EXPECT_NEAR(vel.y(), 0.0, 1e-12);

    // t=T/2：x 在中间，z 最高，水平速度最大，垂直速度为零。
    ASSERT_TRUE(swing.sample(duration * 0.5, foot, vel));
    EXPECT_NEAR(foot.x(), start.x() + 0.03, 1e-12);
    EXPECT_NEAR(foot.y(), start.y() + height, 1e-12);
    EXPECT_NEAR(vel.x(), 2.0 * 0.06 / duration, 1e-12);
    EXPECT_NEAR(vel.y(), 0.0, 1e-12);

    // t=T：终点，速度为零。
    ASSERT_TRUE(swing.sample(duration, foot, vel));
    EXPECT_NEAR(foot.x(), end.x(), 1e-12);
    EXPECT_NEAR(foot.y(), end.y(), 1e-12);
    EXPECT_NEAR(vel.x(), 0.0, 1e-12);
    EXPECT_NEAR(vel.y(), 0.0, 1e-12);
}

TEST(Planner, SwingVelocityMatchesFiniteDifference) {
    quadruped::SwingTrajectory swing;
    const quadruped::Vec2 start(0.0, -0.2253);
    const quadruped::Vec2 end(0.06, -0.2253);
    ASSERT_TRUE(swing.start(start, end, 0.045, 2.8));

    const double dt = 1e-6;
    for (const double t : {0.3, 1.4, 2.5}) {
        quadruped::Vec2 f0, v0, f1, v1;
        ASSERT_TRUE(swing.sample(t - dt, f0, v0));
        ASSERT_TRUE(swing.sample(t + dt, f1, v1));

        const quadruped::Vec2 fd = (f1 - f0) / (2.0 * dt);
        EXPECT_NEAR(v0.x(), fd.x(), 1e-6);
        EXPECT_NEAR(v0.y(), fd.y(), 1e-6);
    }
}

TEST(Planner, SwingRejectsInvalidAndDone) {
    quadruped::SwingTrajectory swing;
    const quadruped::Vec2 start(0.0, -0.2253);
    const quadruped::Vec2 end(0.06, -0.2253);

    // 未 start 时不能采样。
    quadruped::Vec2 foot, vel;
    EXPECT_FALSE(swing.sample(0.0, foot, vel));
    EXPECT_FALSE(swing.done(0.0));

    // 非法参数。
    EXPECT_FALSE(swing.start(start, end, -0.01, 1.0));   // 高度为负
    EXPECT_FALSE(swing.start(start, end, 0.0, 0.0));     // 时长为 0
    EXPECT_FALSE(swing.start(start, end, 0.0, -1.0));    // 时长为负
    EXPECT_FALSE(swing.start(
        quadruped::Vec2(std::numeric_limits<double>::quiet_NaN(), -0.2),
        end, 0.0, 1.0));                                 // NaN 起点
    EXPECT_FALSE(swing.start(
        start, quadruped::Vec2(0.06, -0.21), 0.0, 1.0)); // 终点 z 不同

    // 合法起点。
    ASSERT_TRUE(swing.start(start, end, 0.045, 1.0));
    EXPECT_FALSE(swing.sample(-0.1, foot, vel));
    EXPECT_FALSE(swing.sample(1.01, foot, vel));
    EXPECT_FALSE(swing.sample(
        std::numeric_limits<double>::quiet_NaN(), foot, vel));

    EXPECT_FALSE(swing.done(0.5));
    EXPECT_TRUE(swing.done(1.0));
    EXPECT_TRUE(swing.done(1.1));
    EXPECT_FALSE(swing.done(
        std::numeric_limits<double>::quiet_NaN()));
}