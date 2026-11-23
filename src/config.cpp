#include "config.hpp"

#include <yaml-cpp/yaml.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <string>

namespace quadruped {
namespace {

constexpr double kPi = 3.14159265358979323846;

[[noreturn]] void fail(const std::string& path, const std::string& msg) {
    throw ConfigError("config: " + path + ": " + msg);
}

double deg2rad(double deg) { return deg * kPi / 180.0; }

LegId parseLegId(const std::string& s, const std::string& path) {
    if (s == "FL") return LegId::FL;
    if (s == "FR") return LegId::FR;
    if (s == "RL") return LegId::RL;
    if (s == "RR") return LegId::RR;
    fail(path, "unknown leg '" + s + "'");
}

ControlMode parseControlMode(const std::string& s, const std::string& path) {
    if (s == "joint_pos") return ControlMode::JointPos;
    if (s == "foot_impedance") return ControlMode::FootImpedance;
    if (s == "foot_force") return ControlMode::FootForce;
    if (s == "damping") return ControlMode::Damping;
    fail(path, "unknown control mode '" + s + "'");
}

template <typename T>
T get(const YAML::Node& n, const char* key, const std::string& path) {
    const YAML::Node v = n[key];
    if (!v) fail(path + "." + key, "missing");
    try {
        return v.as<T>();
    } catch (const YAML::Exception& e) {
        fail(path + "." + key, e.what());
    }
}

Vec2 vec2(const YAML::Node& n, const std::string& path) {
    if (!n || !n.IsSequence() || n.size() != 2) fail(path, "expected [x, y]");
    return {n[0].as<double>(), n[1].as<double>()};
}

std::array<double, 2> vec2d(const YAML::Node& n, const std::string& path) {
    if (!n || !n.IsSequence() || n.size() != 2) fail(path, "expected 2 values");
    return {n[0].as<double>(), n[1].as<double>()};
}

std::array<int, 2> vec2i(const YAML::Node& n, const std::string& path) {
    if (!n || !n.IsSequence() || n.size() != 2) fail(path, "expected 2 ints");
    return {n[0].as<int>(), n[1].as<int>()};
}

Vec3 vec3(const YAML::Node& n, const std::string& path) {
    if (!n || !n.IsSequence() || n.size() != 3) fail(path, "expected 3 values");
    return {n[0].as<double>(), n[1].as<double>(), n[2].as<double>()};
}

std::array<double, kMaxLegs> vec4d(const YAML::Node& n, const std::string& path) {
    if (!n || !n.IsSequence() || n.size() != kMaxLegs) fail(path, "expected 4 values");
    std::array<double, kMaxLegs> out{};
    for (std::size_t i = 0; i < kMaxLegs; ++i) out[i] = n[i].as<double>();
    return out;
}

std::array<LegId, kMaxLegs> legOrder(const YAML::Node& n, const std::string& path) {
    if (!n || !n.IsSequence() || n.size() != kMaxLegs) fail(path, "expected 4 legs");
    std::array<LegId, kMaxLegs> out{};
    for (std::size_t i = 0; i < kMaxLegs; ++i) {
        out[i] = parseLegId(n[i].as<std::string>(), path + "[" + std::to_string(i) + "]");
    }
    return out;
}

void requireFinite(double v, const std::string& path) {
    if (!std::isfinite(v)) fail(path, "must be finite");
}

void validate(const RobotConfig& c) {
    if (c.num_legs < 1 || c.num_legs > kMaxLegs) fail("legs", "count must be 1..4");
    if (c.num_motors < 1 || c.num_motors > kMaxMotors) fail("motors", "count must be 1..8");
    if (c.name.empty()) fail("robot.name", "empty");
    if (!(c.mass > 0.0)) fail("robot.mass", "must be > 0");
    if (!(c.stand_height > 0.0)) fail("robot.stand_height", "must be > 0");
    if (!(c.loop_hz > 0.0)) fail("robot.loop_hz", "must be > 0");

    if (c.bus.port.empty()) fail("bus.port", "empty");
    if (c.bus.baud != 4000000) fail("bus.baud", "M8010 requires 4000000");
    if (c.bus.timeout_ms <= 0) fail("bus.timeout_ms", "must be > 0");
    if (c.bus.timeout_ms * c.loop_hz >= 1000.0) {
        fail("bus.timeout_ms", "must be < control period");
    }

    for (int i = 0; i < kMaxLegs; ++i) {
        const auto& leg = c.legs[i];
        if (leg.name.empty()) continue;
        const std::string p = "legs[" + leg.name + "]";
        if (!(leg.L1 > 0.0 && leg.L2 > 0.0 && leg.Lf > 0.0)) {
            fail(p, "link length must be > 0");
        }
        requireFinite(leg.hip_xz.x(), p + ".hip_xz");
        requireFinite(leg.hip_xz.y(), p + ".hip_xz");
        requireFinite(leg.gamma_rad, p + ".gamma_deg");
        for (double a : leg.alpha_rad) requireFinite(a, p + ".alpha_deg");
        for (double b : leg.beta_rad) requireFinite(b, p + ".beta_deg");
        for (int s : leg.axis_sign) {
            if (s != 1 && s != -1) fail(p + ".axis_sign", "must be +/-1");
        }
        if (leg.fk_branch != 1 && leg.fk_branch != -1) {
            fail(p + ".fk_branch", "must be +/-1");
        }
        for (int b : leg.ik_branch) {
            if (b != 1 && b != -1) fail(p + ".ik_branch", "must be +/-1");
        }
        if (!(leg.q_min_rad[0] < leg.q_max_rad[0] &&
              leg.q_min_rad[1] < leg.q_max_rad[1])) {
            fail(p, "q_min_rad must be < q_max_rad");
        }
        if (!(std::abs(leg.foot_y) > 0.0)) fail(p + ".foot_y", "must be non-zero");
    }

    for (int slot = 0; slot < c.num_motors; ++slot) {
        const auto& m = c.motors[slot];
        const std::string p = "motors[" + std::to_string(slot) + "]";
        if (m.slot != slot) fail(p, "slot gap/duplicate");
        if (m.id < 0 || m.id > 14) fail(p + ".id", "must be 0..14");
        if (c.legs[legIndex(m.leg)].name.empty()) fail(p + ".leg", "unknown leg");
        if (m.branch != 0 && m.branch != 1) fail(p + ".branch", "must be 0/1");
        if (m.sign != 1 && m.sign != -1) fail(p + ".sign", "must be +/-1");
        if (!(m.gear > 0.0)) fail(p + ".gear", "must be > 0");
        requireFinite(m.zero, p + ".zero");
        if (m.kp_sdk < 0.0 || m.kp_sdk > 25.599) fail(p + ".kp_sdk", "must be 0..25.599");
        if (m.kd_sdk < 0.0 || m.kd_sdk > 25.599) fail(p + ".kd_sdk", "must be 0..25.599");
        if (m.kp_sdk > c.safety.kp_sdk_max) fail(p + ".kp_sdk", "> safety.kp_sdk_max");
        if (m.kd_sdk > c.safety.kd_sdk_max) fail(p + ".kd_sdk", "> safety.kd_sdk_max");
        if (!(m.tau_ff_max_rotor > 0.0)) fail(p + ".tau_ff_max_rotor", "must be > 0");
        if (m.tau_ff_max_rotor > c.safety.tau_total_max_rotor) {
            fail(p + ".tau_ff_max_rotor", "> safety.tau_total_max_rotor");
        }
    }

    if (c.legs[legIndex(c.bench.leg)].name.empty()) fail("bench.leg", "unknown leg");
    if (c.bench.motor_slots[0] == c.bench.motor_slots[1]) {
        fail("bench.motor_slots", "duplicate");
    }
    std::array<bool, 2> bench_branch{};
    for (int slot : c.bench.motor_slots) {
        if (slot < 0 || slot >= c.num_motors) fail("bench.motor_slots", "out of range");
        const auto& m = c.motors[slot];
        if (m.leg != c.bench.leg) fail("bench.motor_slots", "motor not on bench leg");
        if (m.branch != 0 && m.branch != 1) fail("bench.motor_slots", "bad branch");
        if (bench_branch[m.branch]) fail("bench.motor_slots", "duplicate branch");
        bench_branch[m.branch] = true;
    }
    if (!bench_branch[0] || !bench_branch[1]) {
        fail("bench.motor_slots", "need branch 0 and 1");
    }
    if (!(c.bench.tau_ff_max_rotor > 0.0)) {
        fail("bench.tau_ff_max_rotor", "must be > 0");
    }
    if (c.bench.tau_ff_max_rotor > c.safety.tau_total_max_rotor) {
        fail("bench.tau_ff_max_rotor", "> safety.tau_total_max_rotor");
    }
    if (!(c.bench.swing.height > 0.0) || !(c.bench.swing.duration > 0.0)) {
        fail("bench.swing", "height/duration must be > 0");
    }

    if (!(c.gait.period > 0.0)) fail("planning.gait.period", "must be > 0");
    if (!(c.gait.duty > 0.0 && c.gait.duty < 1.0)) {
        fail("planning.gait.duty", "must be in (0, 1)");
    }
    if (!(c.gait.lift > 0.0) || !(c.gait.stride > 0.0)) {
        fail("planning.gait", "lift/stride must be > 0");
    }
    std::array<bool, kMaxLegs> gait_seen{};
    for (LegId id : c.gait.leg_order) {
        const int idx = legIndex(id);
        if (gait_seen[idx]) fail("planning.gait.leg_order", "duplicate leg");
        gait_seen[idx] = true;
    }
    for (double p : c.gait.phase_offset) {
        if (!(p >= 0.0 && p < 1.0)) fail("planning.gait.phase_offset", "must be in [0, 1)");
    }

    const auto& leg_ctl = c.control.leg;
    if (leg_ctl.joint_kp < 0.0 || leg_ctl.joint_kd < 0.0 ||
        leg_ctl.foot_kp < 0.0 || leg_ctl.foot_kd < 0.0) {
        fail("control.leg", "gains must be >= 0");
    }
    const auto& body_ctl = c.control.body;
    if (body_ctl.height_kp < 0.0 || body_ctl.height_kd < 0.0 ||
        body_ctl.attitude_kp < 0.0 || body_ctl.attitude_kd < 0.0) {
        fail("control.body", "gains must be >= 0");
    }

    if (c.imu.rate_hz <= 0) fail("imu.rate_hz", "must be > 0");
    if (c.imu.enabled && c.imu.model == "none") {
        fail("imu.model", "must not be none when enabled");
    }
    requireFinite(c.imu.mount_pos.x(), "imu.mount_pos");
    requireFinite(c.imu.mount_pos.y(), "imu.mount_pos");
    requireFinite(c.imu.mount_pos.z(), "imu.mount_pos");
    requireFinite(c.imu.mount_euler_rad.x(), "imu.mount_euler_deg");
    requireFinite(c.imu.mount_euler_rad.y(), "imu.mount_euler_deg");
    requireFinite(c.imu.mount_euler_rad.z(), "imu.mount_euler_deg");

    if (c.safety.q_margin_rad < 0.0) fail("safety.q_margin_rad", "must be >= 0");
    if (!(c.safety.dq_max_joint_rad_s > 0.0)) fail("safety.dq_max_joint_rad_s", "must be > 0");
    if (!(c.safety.tau_total_max_joint > 0.0)) fail("safety.tau_total_max_joint", "must be > 0");
    if (!(c.safety.tau_total_max_rotor > 0.0)) fail("safety.tau_total_max_rotor", "must be > 0");
    if (c.safety.kp_sdk_max < 0.0 || c.safety.kp_sdk_max > 25.599) {
        fail("safety.kp_sdk_max", "must be 0..25.599");
    }
    if (c.safety.kd_sdk_max < 0.0 || c.safety.kd_sdk_max > 25.599) {
        fail("safety.kd_sdk_max", "must be 0..25.599");
    }
    if (!(c.safety.temp_max > 0.0)) fail("safety.temp_max", "must be > 0");
    if (!(c.safety.tracking_error_max_rad > 0.0)) {
        fail("safety.tracking_error_max_rad", "must be > 0");
    }
    if (c.safety.loop_deadline_ms <= 0) fail("safety.loop_deadline_ms", "must be > 0");
    if (c.safety.loop_deadline_ms < 1000.0 / c.loop_hz) {
        fail("safety.loop_deadline_ms", "shorter than control period");
    }

    if (c.logging.path.empty()) fail("logging.path", "empty");
}

} // namespace

RobotConfig loadConfig(const std::string& path) {
    YAML::Node root;
    try {
        root = YAML::LoadFile(path);
    } catch (const YAML::Exception& e) {
        throw ConfigError("config: " + path + ": " + e.what());
    }

    RobotConfig c;
    c.schema_version = get<int>(root, "schema_version", "root");
    if (c.schema_version != 1) fail("schema_version", "unsupported");

    const auto robot = root["robot"];
    c.name = get<std::string>(robot, "name", "robot");
    c.mass = get<double>(robot, "mass", "robot");
    c.stand_height = get<double>(robot, "stand_height", "robot");
    c.loop_hz = get<double>(robot, "loop_hz", "robot");

    const auto bus = root["bus"];
    c.bus.port = get<std::string>(bus, "port", "bus");
    c.bus.baud = get<int>(bus, "baud", "bus");
    c.bus.timeout_ms = get<int>(bus, "timeout_ms", "bus");

    const auto legs = root["legs"];
    if (!legs || !legs.IsSequence()) fail("legs", "expected sequence");
    for (std::size_t i = 0; i < legs.size(); ++i) {
        const auto n = legs[i];
        const std::string p = "legs[" + std::to_string(i) + "]";
        LegConfig leg;
        leg.name = get<std::string>(n, "name", p);
        leg.id = parseLegId(leg.name, p + ".name");
        leg.hip_xz = vec2(n["hip_xz"], p + ".hip_xz");
        leg.L1 = get<double>(n, "L1", p);
        leg.L2 = get<double>(n, "L2", p);
        leg.Lf = get<double>(n, "Lf", p);

        const auto alpha = vec2d(n["alpha_deg"], p + ".alpha_deg");
        const auto beta = vec2d(n["beta_deg"], p + ".beta_deg");
        leg.alpha_rad = {deg2rad(alpha[0]), deg2rad(alpha[1])};
        leg.beta_rad = {deg2rad(beta[0]), deg2rad(beta[1])};
        leg.gamma_rad = deg2rad(get<double>(n, "gamma_deg", p));

        leg.axis_sign = vec2i(n["axis_sign"], p + ".axis_sign");
        leg.fk_branch = get<int>(n, "fk_branch", p);
        leg.ik_branch = vec2i(n["ik_branch"], p + ".ik_branch");
        leg.q_min_rad = vec2d(n["q_min_rad"], p + ".q_min_rad");
        leg.q_max_rad = vec2d(n["q_max_rad"], p + ".q_max_rad");
        leg.limits_valid = get<bool>(n, "limits_valid", p);
        leg.foot_y = get<double>(n, "foot_y", p);

        const int idx = legIndex(leg.id);
        if (!c.legs[idx].name.empty()) fail(p, "duplicate leg " + leg.name);
        c.legs[idx] = leg;
        c.num_legs++;
    }

    const auto motors = root["motors"];
    if (!motors || !motors.IsSequence()) fail("motors", "expected sequence");
    std::array<bool, kMaxMotors> seen_slot{};
    std::array<bool, 16> seen_id{};
    std::array<std::array<bool, 2>, kMaxLegs> seen_branch{};
    for (std::size_t i = 0; i < motors.size(); ++i) {
        const auto n = motors[i];
        const std::string p = "motors[" + std::to_string(i) + "]";
        MotorConfig m;
        m.slot = get<int>(n, "slot", p);
        m.id = get<int>(n, "id", p);
        m.leg = parseLegId(get<std::string>(n, "leg", p), p + ".leg");
        m.branch = get<int>(n, "branch", p);
        m.sign = get<int>(n, "sign", p);
        m.gear = get<double>(n, "gear", p);
        m.zero = get<double>(n, "zero", p);
        m.zero_valid = get<bool>(n, "zero_valid", p);
        m.kp_sdk = get<double>(n, "kp_sdk", p);
        m.kd_sdk = get<double>(n, "kd_sdk", p);
        m.tau_ff_max_rotor = get<double>(n, "tau_ff_max_rotor", p);

        if (m.slot < 0 || m.slot >= kMaxMotors) fail(p + ".slot", "out of range");
        if (seen_slot[m.slot]) fail(p + ".slot", "duplicate");
        if (m.id < 0 || m.id > 14) fail(p + ".id", "must be 0..14");
        if (seen_id[m.id]) fail(p + ".id", "duplicate");
        if (m.branch != 0 && m.branch != 1) fail(p + ".branch", "must be 0/1");
        if (c.legs[legIndex(m.leg)].name.empty()) fail(p + ".leg", "unknown leg");
        const int leg_idx = legIndex(m.leg);
        if (seen_branch[leg_idx][m.branch]) fail(p + ".branch", "duplicate leg/branch");

        seen_slot[m.slot] = true;
        seen_id[m.id] = true;
        seen_branch[leg_idx][m.branch] = true;
        c.motors[m.slot] = m;
        c.num_motors++;
    }

    const auto bench = root["bench"];
    c.bench.leg = parseLegId(get<std::string>(bench, "leg", "bench"), "bench.leg");
    c.bench.motor_slots = vec2i(bench["motor_slots"], "bench.motor_slots");
    c.bench.tau_ff_max_rotor = get<double>(bench, "tau_ff_max_rotor", "bench");
    const auto swing = bench["swing"];
    c.bench.swing.height = get<double>(swing, "height", "bench.swing");
    c.bench.swing.duration = get<double>(swing, "duration", "bench.swing");

    const auto planning = root["planning"];
    const auto gait = planning["gait"];
    c.gait.period = get<double>(gait, "period", "planning.gait");
    c.gait.duty = get<double>(gait, "duty", "planning.gait");
    c.gait.lift = get<double>(gait, "lift", "planning.gait");
    c.gait.stride = get<double>(gait, "stride", "planning.gait");
    c.gait.leg_order = legOrder(gait["leg_order"], "planning.gait.leg_order");
    c.gait.phase_offset = vec4d(gait["phase_offset"], "planning.gait.phase_offset");

    const auto control = root["control"];
    const auto leg_ctl = control["leg"];
    c.control.leg.mode = parseControlMode(
        get<std::string>(leg_ctl, "mode", "control.leg"), "control.leg.mode");
    c.control.leg.joint_kp = get<double>(leg_ctl, "joint_kp", "control.leg");
    c.control.leg.joint_kd = get<double>(leg_ctl, "joint_kd", "control.leg");
    c.control.leg.foot_kp = get<double>(leg_ctl, "foot_kp", "control.leg");
    c.control.leg.foot_kd = get<double>(leg_ctl, "foot_kd", "control.leg");
    const auto body_ctl = control["body"];
    c.control.body.height_kp = get<double>(body_ctl, "height_kp", "control.body");
    c.control.body.height_kd = get<double>(body_ctl, "height_kd", "control.body");
    c.control.body.attitude_kp = get<double>(body_ctl, "attitude_kp", "control.body");
    c.control.body.attitude_kd = get<double>(body_ctl, "attitude_kd", "control.body");

    const auto imu = root["imu"];
    c.imu.enabled = get<bool>(imu, "enabled", "imu");
    c.imu.model = get<std::string>(imu, "model", "imu");
    c.imu.rate_hz = get<int>(imu, "rate_hz", "imu");
    c.imu.mount_pos = vec3(imu["mount_pos"], "imu.mount_pos");
    const Vec3 euler_deg = vec3(imu["mount_euler_deg"], "imu.mount_euler_deg");
    c.imu.mount_euler_rad = {deg2rad(euler_deg.x()), deg2rad(euler_deg.y()),
                             deg2rad(euler_deg.z())};

    const auto safety = root["safety"];
    c.safety.q_margin_rad = get<double>(safety, "q_margin_rad", "safety");
    c.safety.dq_max_joint_rad_s = get<double>(safety, "dq_max_joint_rad_s", "safety");
    c.safety.tau_total_max_joint = get<double>(safety, "tau_total_max_joint", "safety");
    c.safety.tau_total_max_rotor = get<double>(safety, "tau_total_max_rotor", "safety");
    c.safety.kp_sdk_max = get<double>(safety, "kp_sdk_max", "safety");
    c.safety.kd_sdk_max = get<double>(safety, "kd_sdk_max", "safety");
    c.safety.temp_max = get<double>(safety, "temp_max", "safety");
    c.safety.tracking_error_max_rad =
        get<double>(safety, "tracking_error_max_rad", "safety");
    c.safety.loop_deadline_ms = get<int>(safety, "loop_deadline_ms", "safety");

    const auto logging = root["logging"];
    c.logging.path = get<std::string>(logging, "path", "logging");
    c.logging.every_cycle = get<bool>(logging, "every_cycle", "logging");

    validate(c);
    return c;
}

} // namespace quadruped
