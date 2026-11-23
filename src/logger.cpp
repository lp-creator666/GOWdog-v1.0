#include "logger.hpp"

#include <chrono>
#include <filesystem>
#include <system_error>
#include <type_traits>

namespace quadruped {

static_assert(std::is_trivially_copyable_v<LogHeader>);
static_assert(std::is_trivially_copyable_v<LogRecord>);

uint64_t nowNs() {
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count());
}

Logger::~Logger() {
    close();
}


bool Logger::open(const std::string& path, uint32_t n_motors, uint32_t loop_hz) {
    close();
    records_ = 0;
    start_ns_ = 0;

    if (path.empty() || n_motors < 1 || n_motors > kMaxMotors || loop_hz == 0) {
        return false;
    }

    const std::filesystem::path p(path);
    if (p.has_parent_path()) {
        std::error_code ec;
        std::filesystem::create_directories(p.parent_path(), ec);
        if (ec) return false;
    }

    out_.clear();
    out_.open(path, std::ios::binary | std::ios::trunc);
    if (!out_.is_open()) return false;

    header_ = LogHeader{};
    header_.record_bytes = static_cast<uint32_t>(sizeof(LogRecord));
    header_.n_motors = n_motors;
    header_.loop_hz = loop_hz;
    start_ns_ = nowNs();
    header_.start_ns = start_ns_;

    out_.write(reinterpret_cast<const char*>(&header_), sizeof(header_));
    if (!out_) {
        out_.close();
        return false;
    }

    out_.flush();
    return out_.good();
}

bool Logger::write(const LogRecord& r) {
    if (!out_.is_open() || r.n > kMaxMotors) return false;

    out_.write(reinterpret_cast<const char*>(&r), sizeof(r));
    if (!out_) return false;

    ++records_;
    if (records_ % 200 == 0) out_.flush();
    return out_.good();
}

void Logger::close() {
    if (!out_.is_open()) return;
    out_.flush();
    out_.close();
}

bool Logger::good() const {
    return out_.is_open() && out_.good();
}

} 
