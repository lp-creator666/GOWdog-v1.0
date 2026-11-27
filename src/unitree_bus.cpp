#include "bus.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <vector>

#if defined(QUADRUPED_WITH_HW)
#include <serialPort/SerialPort.h>
#include <unitreeMotor/unitreeMotor.h>
#endif

namespace {

uint32_t elapsedUs(std::chrono::steady_clock::time_point t0) {
    const auto us = std::chrono::duration_cast<std::chrono::microseconds>(
                        std::chrono::steady_clock::now() - t0)
                        .count();
    if (us <= 0) return 0;
    return static_cast<uint32_t>(
        std::min<int64_t>(us, std::numeric_limits<uint32_t>::max()));
}

}  // namespace

namespace quadruped {

#if defined(QUADRUPED_WITH_HW)

class UnitreeBus final : public MotorBus {
public:
    ~UnitreeBus() override { close(); }

    bool open(const BusConfig& bus, const MotorConfig* motors, int n) override;
    void close() override;
    bool exchange(const MotorCommand* cmd, MotorFeedback* fb, int n) override;
    BusStats stats() const override;

private:
    std::vector<std::unique_ptr<SerialPort>> ports_;
    unsigned short mode_ = 0;
    int n_ = 0;
    std::array<MotorConfig, kMaxMotors> cfg_{};
    std::array<MotorCmd, kMaxMotors> cmd_{};
    std::array<MotorData, kMaxMotors> data_{};
    BusStats stats_{};
};

bool UnitreeBus::open(const BusConfig& bus, const MotorConfig* motors, int n) {
    if (!ports_.empty()) close();
    n_ = 0;
    if (!motors || n < 1 || n > kMaxMotors || bus.ports.size() != 4) return false;

    try {
        for (const std::string& path : bus.ports) {
            ports_.push_back(std::make_unique<SerialPort>(
                path, 16, static_cast<uint32_t>(bus.baud),
                static_cast<size_t>(std::max(1, bus.timeout_ms)) * 1000));
        }
        mode_ = static_cast<unsigned short>(
            queryMotorMode(MotorType::GO_M8010_6, MotorMode::FOC));
        n_ = n;
        stats_ = {};
        for (int i = 0; i < n; ++i) {
            if (motors[i].port < 0 ||
                motors[i].port >= static_cast<int>(ports_.size())) {
                throw std::runtime_error("motor port index out of range");
            }
            cfg_[i] = motors[i];
            cmd_[i].motorType = MotorType::GO_M8010_6;
            cmd_[i].mode = mode_;
            cmd_[i].id = static_cast<unsigned short>(motors[i].id);
            cmd_[i].q = cmd_[i].dq = cmd_[i].tau = 0.0f;
            cmd_[i].kp = cmd_[i].kd = 0.0f;
            cmd_[i].Res.u32 = 0;
            data_[i].motorType = MotorType::GO_M8010_6;
        }
    } catch (const std::exception& e) {
        std::cerr << "UnitreeBus::open: " << e.what() << '\n';
        close();
        return false;
    }
    return true;
}

void UnitreeBus::close() {
    if (ports_.empty()) {
        n_ = 0;
        return;
    }

    MotorCmd z;
    z.motorType = MotorType::GO_M8010_6;
    z.mode = mode_;
    z.q = z.dq = z.tau = z.kp = z.kd = 0.0f;
    z.Res.u32 = 0;
    MotorData d;
    d.motorType = MotorType::GO_M8010_6;

    for (int i = 0; i < n_; ++i) {
        z.id = cmd_[i].id;
        auto& port = ports_[cfg_[i].port];
        try {
            port->sendRecv(&z, &d);
        } catch (...) {
        }
    }
    ports_.clear();
    n_ = 0;
}

bool UnitreeBus::exchange(const MotorCommand* cmd, MotorFeedback* fb, int n) {
    if (ports_.empty() || !cmd || !fb || n != n_) return false;

    const auto t0 = std::chrono::steady_clock::now();
    bool all = true;
    for (int i = 0; i < n; ++i) {
        auto& c = cmd_[i];
        c.q = cmd[i].q;
        c.dq = cmd[i].dq;
        c.tau = cmd[i].tau;
        c.kp = cmd[i].kp;
        c.kd = cmd[i].kd;

        data_[i].correct = false;
        const bool ok = ports_[cfg_[i].port]->sendRecv(&c, &data_[i]);
        const auto& d = data_[i];
        auto& f = fb[i];

        f.q = d.q;
        f.dq = d.dq;
        f.tau = d.tau;
        f.temp = static_cast<int8_t>(d.temp);
        f.id = static_cast<uint8_t>(d.motor_id);
        f.mode = static_cast<uint8_t>(d.mode);
        f.error = static_cast<uint8_t>(d.merror);
        f.stamp_ns = nowNs();
        f.valid = ok && d.correct && d.motor_id == cfg_[i].id &&
                  d.mode == c.mode && std::isfinite(d.q) &&
                  std::isfinite(d.dq) && std::isfinite(d.tau) &&
                  d.merror == 0;

        if (!ok) {
            ++stats_.timeouts;
            all = false;
        } else if (!f.valid) {
            ++stats_.errors;
            all = false;
        }
        if (!f.valid) {
            for (int j = i + 1; j < n; ++j) fb[j] = MotorFeedback{};
            break;
        }
    }

    const uint32_t us = elapsedUs(t0);
    ++stats_.exchanges;
    stats_.last_exchange_us = us;
    stats_.max_exchange_us = std::max(stats_.max_exchange_us, us);
    return all;
}

BusStats UnitreeBus::stats() const { return stats_; }

#else

class UnavailableBus final : public MotorBus {
public:
    bool open(const BusConfig&, const MotorConfig*, int) override { return false; }
    void close() override {}
    bool exchange(const MotorCommand*, MotorFeedback*, int) override { return false; }
    BusStats stats() const override { return {}; }
};

#endif

std::unique_ptr<MotorBus> makeUnitreeBus() {
#if defined(QUADRUPED_WITH_HW)
    return std::make_unique<UnitreeBus>();
#else
    return std::make_unique<UnavailableBus>();
#endif
}

}  // namespace quadruped
