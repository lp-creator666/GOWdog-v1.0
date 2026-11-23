#pragma once

#include <cstdint>
#include <fstream>
#include <string>

#include "types.hpp"

namespace quadruped {

// 单调时钟，纳秒。bench_main 用它填 LogRecord::t_ns。
//nowNs() - logger.startNs() 算出干净的相对实验时间
uint64_t nowNs();

//核对日志文件数据
struct LogHeader {
    char magic[8] = {'Q', 'D', 'L', 'O', 'G', '0', '0', '1'};
    uint32_t version = 1;
    uint32_t record_bytes = 0;
    uint32_t n_motors = 0;
    uint32_t loop_hz = 0;
    uint64_t start_ns = 0;
};

//每5ms写入一次实时反馈打包存盘
struct LogRecord {
    uint64_t t_ns = 0; //记录当前距离日志文件创建时刻（LogHeader::start_ns）过去了多少纳秒
    uint64_t seq = 0;
    uint16_t n = 0;    //实际电机数
    uint16_t valid_mask = 0;
    uint32_t reserved = 0;
    MotorFeedback fb[kMaxMotors]{}; //电机反馈数组
};

class Logger {
public:
    Logger() = default;
    ~Logger();

    Logger(const Logger&) = delete;
    Logger& operator=(const Logger&) = delete;

    bool open(const std::string& path, uint32_t n_motors, uint32_t loop_hz);
    bool write(const LogRecord& r);
    void close();

    bool good() const;
    uint64_t records() const { return records_; }//终端打印总帧数
    uint64_t startNs() const { return start_ns_; }//返回调用 open() 时的时间

private:
    std::ofstream out_;
    LogHeader header_{};
    uint64_t start_ns_ = 0;
    uint64_t records_ = 0;
};

}
