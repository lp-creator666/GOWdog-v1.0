#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>

#include "config.hpp"
#include "controller.hpp"
#include "safety.hpp"
#include "hardware_io.hpp"
#include "logger.hpp"
#include "types.hpp"

TEST(Core, Skeleton) { EXPECT_TRUE(true); }

TEST(Types, Defaults) {
    quadruped::MotorCommand cmd;
    EXPECT_FLOAT_EQ(cmd.q, 0.0f);
    EXPECT_FLOAT_EQ(cmd.dq, 0.0f);
    EXPECT_FLOAT_EQ(cmd.tau, 0.0f);

    quadruped::BodySetpoint body;
    EXPECT_DOUBLE_EQ(body.height, 0.2253);
    EXPECT_DOUBLE_EQ(body.vel_xy.x(), 0.0);
    EXPECT_DOUBLE_EQ(body.vel_xy.y(), 0.0);
    EXPECT_DOUBLE_EQ(body.yaw_rate, 0.0);
}

TEST(Config, Loads) {
    const auto c = quadruped::loadConfig(
        std::string(QUADRUPED_SOURCE_DIR) + "/config/robot.yaml");

    EXPECT_EQ(c.num_legs, 4);
    EXPECT_EQ(c.num_motors, 2);
    EXPECT_EQ(c.name, "gow_dog");
    EXPECT_DOUBLE_EQ(c.mass, 8.108);
    EXPECT_DOUBLE_EQ(c.stand_height, 0.2253);
    EXPECT_DOUBLE_EQ(c.loop_hz, 200.0);

    EXPECT_EQ(c.bus.baud, 4000000);
    EXPECT_EQ(c.bus.timeout_ms, 2);

    const auto& fl = c.legs[quadruped::legIndex(quadruped::LegId::FL)];
    EXPECT_EQ(fl.name, "FL");
    EXPECT_DOUBLE_EQ(fl.hip_xz.x(), 0.23513);
    EXPECT_DOUBLE_EQ(fl.L1, 0.135);
    EXPECT_NEAR(fl.alpha_rad[0], 0.0542, 1e-3);
    EXPECT_NEAR(fl.gamma_rad, -2.1528, 1e-3);
    EXPECT_EQ(fl.axis_sign[0], 1);
    EXPECT_EQ(fl.ik_branch[1], -1);
    EXPECT_DOUBLE_EQ(fl.q_min_rad[0], -1.57);
    EXPECT_DOUBLE_EQ(fl.q_max_rad[1], 1.57);
    EXPECT_DOUBLE_EQ(fl.foot_y, 0.13791);

    // 四条腿都在、左右足端 y 异号（机身系 y 左正右负）。
    EXPECT_EQ(c.legs[quadruped::legIndex(quadruped::LegId::FR)].foot_y < 0.0, true);
    EXPECT_EQ(c.legs[quadruped::legIndex(quadruped::LegId::RL)].foot_y > 0.0, true);
    EXPECT_EQ(c.legs[quadruped::legIndex(quadruped::LegId::RR)].foot_y < 0.0, true);
    EXPECT_FALSE(fl.limits_valid);

    EXPECT_EQ(c.motors[0].id, 0);
    EXPECT_EQ(c.motors[1].id, 1);
    EXPECT_EQ(c.motors[0].sign, 1);
    EXPECT_EQ(c.motors[1].sign, -1);
    EXPECT_DOUBLE_EQ(c.motors[0].gear, 6.33);
    EXPECT_DOUBLE_EQ(c.motors[0].kp_sdk, 0.45);
    EXPECT_DOUBLE_EQ(c.motors[0].tau_ff_max_rotor, 0.30);
    EXPECT_FALSE(c.motors[0].zero_valid);

    EXPECT_EQ(c.bench.leg, quadruped::LegId::FL);
    EXPECT_EQ(c.bench.motor_slots[0], 0);
    EXPECT_EQ(c.bench.motor_slots[1], 1);
    EXPECT_DOUBLE_EQ(c.bench.tau_ff_max_rotor, 0.05);
    EXPECT_DOUBLE_EQ(c.bench.swing.height, 0.045);
    EXPECT_DOUBLE_EQ(c.bench.swing.duration, 2.8);

    EXPECT_DOUBLE_EQ(c.gait.period, 0.5);
    EXPECT_EQ(c.gait.leg_order[1], quadruped::LegId::FR);
    EXPECT_DOUBLE_EQ(c.gait.phase_offset[1], 0.5);

    EXPECT_EQ(c.control.leg.mode, quadruped::ControlMode::JointPos);
    EXPECT_DOUBLE_EQ(c.control.leg.joint_kp, 20.0);
    EXPECT_DOUBLE_EQ(c.control.leg.foot_kp, 800.0);

    EXPECT_FALSE(c.imu.enabled);
    EXPECT_EQ(c.imu.model, "none");
    EXPECT_DOUBLE_EQ(c.imu.mount_euler_rad.x(), 0.0);

    EXPECT_EQ(c.safety.loop_deadline_ms, 10);
    EXPECT_DOUBLE_EQ(c.safety.tau_total_max_joint, 2.5);
    EXPECT_DOUBLE_EQ(c.safety.tau_total_max_rotor, 0.40);
}

TEST(Logger, RoundTrip) {
    const auto path = std::filesystem::temp_directory_path() /
                      "quadruped_logger_roundtrip.bin";
    std::filesystem::remove(path);

    quadruped::Logger log;
    ASSERT_TRUE(log.open(path.string(), 2, 200));

    quadruped::LogRecord r;
    r.t_ns = 123;
    r.seq = 7;
    r.n = 2;
    r.valid_mask = 0x1;
    r.fb[0].q = 1.25f;
    r.fb[0].valid = true;

    ASSERT_TRUE(log.write(r));
    EXPECT_EQ(log.records(), 1u);
    EXPECT_GT(log.startNs(), 0u);
    log.close();

    std::ifstream in(path, std::ios::binary);
    ASSERT_TRUE(in.is_open());

    quadruped::LogHeader h{};
    in.read(reinterpret_cast<char*>(&h), sizeof(h));
    ASSERT_TRUE(in.good());
    EXPECT_EQ(std::string(h.magic, 8), "QDLOG001");
    EXPECT_EQ(h.version, 1u);
    EXPECT_EQ(h.record_bytes, static_cast<uint32_t>(sizeof(quadruped::LogRecord)));
    EXPECT_EQ(h.n_motors, 2u);
    EXPECT_EQ(h.loop_hz, 200u);
    EXPECT_GT(h.start_ns, 0u);

    quadruped::LogRecord back{};
    in.read(reinterpret_cast<char*>(&back), sizeof(back));
    ASSERT_TRUE(in.good());
    EXPECT_EQ(back.seq, 7u);
    EXPECT_EQ(back.n, 2u);
    EXPECT_EQ(back.valid_mask, 0x1u);
    EXPECT_FLOAT_EQ(back.fb[0].q, 1.25f);
    EXPECT_TRUE(back.fb[0].valid);

    std::filesystem::remove(path);
}

TEST(Bus, FakeExchange) {
    auto bus = quadruped::makeFakeBus();

    quadruped::BusConfig bc;
    bc.port = "fake";
    bc.baud = 4000000;
    bc.timeout_ms = 2;

    quadruped::MotorConfig motors[2]{};
    motors[0].id = 0;
    motors[1].id = 1;
    ASSERT_TRUE(bus->open(bc, motors, 2));

    quadruped::MotorCommand cmd[2]{};
    cmd[0].q = 0.5f;
    cmd[1].q = -0.5f;

    quadruped::MotorFeedback fb[2]{};
    ASSERT_TRUE(bus->exchange(cmd, fb, 2));

    EXPECT_FLOAT_EQ(fb[0].q, 0.5f);
    EXPECT_FLOAT_EQ(fb[1].q, -0.5f);
    EXPECT_TRUE(fb[0].valid);
    EXPECT_EQ(bus->stats().exchanges, 1u);
    EXPECT_EQ(bus->stats().timeouts, 0u);

    bus->close();
}

#if defined(QUADRUPED_WITH_SIM)
TEST(Bus, SimOpenAndExchange) {
    const auto cfg = quadruped::loadConfig(
        std::string(QUADRUPED_SOURCE_DIR) + "/config/robot.yaml");

    auto bus = quadruped::makeSimBus(
        std::string(QUADRUPED_SOURCE_DIR) + "/models/robot/robot_sim.xml",
        cfg.loop_hz);
    ASSERT_NE(bus, nullptr);
    ASSERT_TRUE(bus->open(cfg.bus, cfg.motors.data(), 2));

    std::array<quadruped::MotorCommand, 2> cmd{};
    std::array<quadruped::MotorFeedback, 2> fb{};
    ASSERT_TRUE(bus->exchange(cmd.data(), fb.data(), 2));

    for (const auto& f : fb) {
        EXPECT_TRUE(f.valid);
        EXPECT_EQ(f.mode, 1u);
        EXPECT_EQ(f.error, 0u);
        EXPECT_TRUE(std::isfinite(f.q));
        EXPECT_TRUE(std::isfinite(f.dq));
        EXPECT_TRUE(std::isfinite(f.tau));
    }
    EXPECT_EQ(fb[0].id, 0u);
    EXPECT_EQ(fb[1].id, 1u);
    EXPECT_LT(std::abs(fb[0].q), 0.1f);
    EXPECT_LT(std::abs(fb[1].q), 0.1f);
    EXPECT_EQ(bus->stats().exchanges, 1u);
    EXPECT_EQ(bus->stats().errors, 0u);

    bus->close();
}
#endif

namespace {

struct SafetyFixture {
    quadruped::LegConfig leg;
    std::array<quadruped::MotorConfig, 2> motors{};
    quadruped::SafetyConfig safety;
    quadruped::LegState state;
    std::array<quadruped::MotorFeedback, 2> feedback{};
    quadruped::JointCommand joint;
    std::array<quadruped::MotorCommand, 2> motor{};
    uint64_t now_ns = 1000000;

    SafetyFixture() {
        const auto c = quadruped::loadConfig(
            std::string(QUADRUPED_SOURCE_DIR) + "/config/robot.yaml");
        leg = c.legs[quadruped::legIndex(quadruped::LegId::FL)];
        leg.limits_valid = true;
        motors = {c.motors[0], c.motors[1]};
        for (auto& m : motors) m.zero_valid = true;
        safety = c.safety;

        state.valid = true;
        for (int i = 0; i < 2; ++i) {
            feedback[i].valid = true;
            feedback[i].mode = 1;
            feedback[i].temp = 30;
            feedback[i].error = 0;
            motor[i].kp = static_cast<float>(motors[i].kp_sdk);
            motor[i].kd = static_cast<float>(motors[i].kd_sdk);
        }
    }

    quadruped::SafetyGuard guard() const {
        return quadruped::SafetyGuard(leg, motors, safety);
    }

    quadruped::SafetyReport check(quadruped::SafetyGuard& g) const {
        return g.check(state, feedback, joint, motor, now_ns);
    }
};

}  // namespace

TEST(Safety, Ok) {
    SafetyFixture f;
    auto guard = f.guard();
    const auto report = f.check(guard);
    EXPECT_EQ(report.level, quadruped::SafetyLevel::Ok);
    EXPECT_EQ(report.code, static_cast<int>(quadruped::SafetyCode::Ok));
}

TEST(Safety, RejectsUncalibratedLeg) {
    SafetyFixture f;
    f.leg.limits_valid = false;
    auto guard = f.guard();
    EXPECT_EQ(f.check(guard).code,
              static_cast<int>(quadruped::SafetyCode::NotCalibrated));
}

TEST(Safety, RejectsUncalibratedMotor) {
    SafetyFixture f;
    f.motors[0].zero_valid = false;
    auto guard = f.guard();
    EXPECT_EQ(f.check(guard).code,
              static_cast<int>(quadruped::SafetyCode::NotCalibrated));
}

TEST(Safety, RejectsInvalidFeedback) {
    SafetyFixture f;
    f.feedback[0].valid = false;
    auto guard = f.guard();
    EXPECT_EQ(f.check(guard).code,
              static_cast<int>(quadruped::SafetyCode::FeedbackInvalid));
}

TEST(Safety, RejectsNonFocMode) {
    SafetyFixture f;
    f.feedback[0].mode = 0;
    auto guard = f.guard();
    EXPECT_EQ(f.check(guard).code,
              static_cast<int>(quadruped::SafetyCode::FeedbackMode));
}

TEST(Safety, RejectsMotorError) {
    SafetyFixture f;
    f.feedback[0].error = 1;
    auto guard = f.guard();
    EXPECT_EQ(f.check(guard).code,
              static_cast<int>(quadruped::SafetyCode::FeedbackError));
}

TEST(Safety, RejectsOverTemperature) {
    SafetyFixture f;
    f.feedback[0].temp = 61;
    auto guard = f.guard();
    EXPECT_EQ(f.check(guard).code,
              static_cast<int>(quadruped::SafetyCode::OverTemperature));
}

TEST(Safety, RejectsJointLimit) {
    SafetyFixture f;
    f.state.joint.q[0] =
        f.leg.q_max_rad[0] - f.safety.q_margin_rad + 1e-6;
    auto guard = f.guard();
    EXPECT_EQ(f.check(guard).code,
              static_cast<int>(quadruped::SafetyCode::JointLimit));
}

TEST(Safety, RejectsJointVelocity) {
    SafetyFixture f;
    f.state.joint.dq[0] = f.safety.dq_max_joint_rad_s + 0.01;
    auto guard = f.guard();
    EXPECT_EQ(f.check(guard).code,
              static_cast<int>(quadruped::SafetyCode::JointVelocity));
}

TEST(Safety, RejectsJointTorque) {
    SafetyFixture f;
    f.state.joint.tau[0] = f.safety.tau_total_max_joint + 0.1;
    auto guard = f.guard();
    EXPECT_EQ(f.check(guard).code,
              static_cast<int>(quadruped::SafetyCode::JointTorque));
}

TEST(Safety, RejectsTrackingError) {
    SafetyFixture f;
    f.joint.q_des[0] = 0.3;
    auto guard = f.guard();
    EXPECT_EQ(f.check(guard).code,
              static_cast<int>(quadruped::SafetyCode::TrackingError));
}

TEST(Safety, RejectsMotorGain) {
    SafetyFixture f;
    f.motor[0].kp = static_cast<float>(f.safety.kp_sdk_max + 0.1);
    auto guard = f.guard();
    EXPECT_EQ(f.check(guard).code,
              static_cast<int>(quadruped::SafetyCode::MotorGain));
}

TEST(Safety, RejectsMotorTorque) {
    SafetyFixture f;
    f.motor[0].tau = static_cast<float>(
        f.safety.tau_total_max_rotor + 0.01);
    auto guard = f.guard();
    EXPECT_EQ(f.check(guard).code,
              static_cast<int>(quadruped::SafetyCode::JointTorque));
}

TEST(Safety, RejectsInvalidCommand) {
    SafetyFixture f;
    f.joint.q_des[0] = std::numeric_limits<double>::quiet_NaN();
    auto guard = f.guard();
    EXPECT_EQ(f.check(guard).code,
              static_cast<int>(quadruped::SafetyCode::CommandInvalid));
}

TEST(Safety, RejectsTimeout) {
    SafetyFixture f;
    auto guard = f.guard();
    EXPECT_EQ(f.check(guard).level, quadruped::SafetyLevel::Ok);

    f.now_ns += static_cast<uint64_t>(f.safety.loop_deadline_ms) * 1000000ULL +
                1000000ULL;
    EXPECT_EQ(f.check(guard).code,
              static_cast<int>(quadruped::SafetyCode::Timeout));
}

TEST(Safety, ResetClearsTimeoutBaseline) {
    SafetyFixture f;
    auto guard = f.guard();
    ASSERT_EQ(f.check(guard).level, quadruped::SafetyLevel::Ok);

    f.now_ns += static_cast<uint64_t>(f.safety.loop_deadline_ms) * 1000000ULL +
                1000000ULL;
    ASSERT_EQ(f.check(guard).code,
              static_cast<int>(quadruped::SafetyCode::Timeout));

    guard.reset();
    EXPECT_EQ(f.check(guard).level, quadruped::SafetyLevel::Ok);
}

TEST(LegController, JointPosAndFirmwareGains) {
    quadruped::LegControlConfig cfg;
    cfg.mode = quadruped::ControlMode::JointPos;
    cfg.joint_kp = 20.0;
    cfg.joint_kd = 1.0;

    std::array<quadruped::MotorConfig, 2> motors{};
    motors[0].kp_sdk = 0.45;
    motors[0].kd_sdk = 0.02;
    motors[1].kp_sdk = 0.40;
    motors[1].kd_sdk = 0.01;

    quadruped::LegController controller(cfg, motors);
    quadruped::JointCommand joint_cmd;
    controller.jointPos(quadruped::Vec2(0.1, -0.2), joint_cmd);

    EXPECT_DOUBLE_EQ(joint_cmd.q_des[0], 0.1);
    EXPECT_DOUBLE_EQ(joint_cmd.q_des[1], -0.2);
    EXPECT_DOUBLE_EQ(joint_cmd.dq_des[0], 0.0);
    EXPECT_DOUBLE_EQ(joint_cmd.dq_des[1], 0.0);
    EXPECT_DOUBLE_EQ(joint_cmd.tau_ff[0], 0.0);
    EXPECT_DOUBLE_EQ(joint_cmd.tau_ff[1], 0.0);

    std::array<quadruped::MotorCommand, 2> motor{};
    motor[0].q = 1.0f;
    motor[0].tau = 0.03f;
    controller.applyFirmwareGains(motor);

    EXPECT_FLOAT_EQ(motor[0].kp, 0.45f);
    EXPECT_FLOAT_EQ(motor[0].kd, 0.02f);
    EXPECT_FLOAT_EQ(motor[1].kp, 0.40f);
    EXPECT_FLOAT_EQ(motor[1].kd, 0.01f);
    EXPECT_FLOAT_EQ(motor[0].q, 1.0f);
    EXPECT_FLOAT_EQ(motor[0].tau, 0.03f);
}
