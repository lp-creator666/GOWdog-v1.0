# Unitree GO-M8010-6 SDK 说明与方案 A 落地

> 日期：2026-11-12  
> 对象：官方 SDK `third_party/unitree` + 新工程 `quadruped_controller`  
> 决定：**只做方案 A：官方 SDK + 薄封装**；不做 clean-room 协议层（B）。  
> 目标平台：Orange Pi 5 Pro（ARM64）、小主机（x86-64）。

---

## 0. 先纠正一个说法

`third_party/unitree` **不是官方例程**，而是：

- `include/`：官方 C++ 接口头（`MotorCmd`/`MotorData`/`SerialPort`/协议结构/CRC）；
- `lib/`：官方预编译实现（x86-64 / ARM64 两个 `.so`）；
- `motor_tools/`：官方电机配置/固件工具（arm32/arm64/x86-64）；
- `LICENSE`/`README.md`：来源与授权。

例程源码在官方仓库的 `example/`，本目录是裁剪后的运行子集。你们自己的 `leg_driver.cpp` 才是“例程”。

---

## 1. 文件逐项说明

| 文件 | 作用 | 8010 需要吗 | 方案 A 怎么用 |
|---|---|---|---|
| `include/unitreeMotor/unitreeMotor.h` | `MotorType`、`MotorMode`、`MotorCmd`、`MotorData`、`queryMotorMode()`、`queryGearRatio()` | 要 | 只在 `hardware_io.cpp` include |
| `include/unitreeMotor/include/motor_msg_GO-M8010-6.h` | 17 字节命令 / 16 字节反馈的 packed 结构 | 要 | SDK 内部用；不需要自己解析 |
| `include/unitreeMotor/include/motor_msg_A1B1.h` | A1/B1 协议 | 不需要 | 官方头依赖它，保留；8010 不用 |
| `include/serialPort/SerialPort.h` | 4 Mbps、8N1、非阻塞、超时、`sendRecv` | 要 | `UnitreeBus` 持有 `SerialPort` |
| `include/serialPort/include/errorClass.h` | `IOException` | 要 | `SerialPort` 构造异常时捕获 |
| `include/IOPort/IOPort.h` | 串口基类 | 要 | SDK 内部 |
| `include/crc/crc_ccitt.h` | CRC-CCITT 查表/函数 | 要 | SDK 内部 |
| `include/crc/crc32.h` | CRC32 | 不需要 | 8010 不用 |
| `lib/libUnitreeMotorSDK_Linux64.so` | x86-64 实现 | 要（x86） | 链接 |
| `lib/libUnitreeMotorSDK_Arm64.so` | ARM64 实现 | 要（ARM64） | 链接 |
| `motor_tools/..._arm64_Linux/` | 官方工具 | 配置用 | 放 Orange Pi；不进 build |
| `motor_tools/..._x86_64_Linux/` | 官方工具 | 配置用 | 放小主机；不进 build |
| `motor_tools/..._arm32_Linux/` | 官方工具 | 不用 | arm32 没有 SDK 库，当前不用 |
| `LICENSE` / `README.md` | 来源/授权 | 保留 | 不修改 |

**一句话**：`include/` 是声明，`.so` 是实现；用 A 时，CRC/字节序/截断/串口都由 `.so` 负责，你只负责“喂正确的转子侧数值 + 检查反馈”。

---

## 2. 官方仓库的架构支持

| 内容 | 路径 | 架构 |
|---|---|---|
| SDK 库 | `lib/libUnitreeMotorSDK_Linux64.so` | x86-64 |
| SDK 库 | `lib/libUnitreeMotorSDK_Arm64.so` | ARM64 |
| 工具 | `motor_tools/..._arm64_Linux/` | ARM64 |
| 工具 | `motor_tools/..._x86_64_Linux/` | x86-64 |
| 工具 | `motor_tools/..._arm32_Linux/` | ARM32 |

- **没有 arm32 的 SDK 库**；arm32 只有工具。
- 官方 `CMakeLists.txt`：`aarch64` 选 `Arm64.so`，否则 `Linux64.so`。
- 参考：[官方仓库](https://github.com/unitreerobotics/unitree_actuator_sdk)、[lib](https://github.com/unitreerobotics/unitree_actuator_sdk/tree/main/lib)、[motor_tools](https://github.com/unitreerobotics/unitree_actuator_sdk/tree/main/motor_tools)、[CMakeLists.txt](https://github.com/unitreerobotics/unitree_actuator_sdk/blob/main/CMakeLists.txt)。

**结论**：Orange Pi 5 Pro（ARM64）和小主机（x86-64）都可以用 A；只有 arm32/其他架构才需要重写协议层。

---

## 3. `.so` 里有什么

`nm -D` 的导出符号主要是：

```text
MotorCmd::modify_data(MotorCmd*)
MotorCmd::get_motor_send_data()
MotorData::extract_data(MotorData*)
MotorData::get_motor_recv_data()
SerialPort::SerialPort(...) / sendRecv(MotorCmd*, MotorData*) / send / recv
queryMotorMode(MotorType, MotorMode)
queryGearRatio(MotorType)
```

也就是说：

- `MotorCmd::modify_data` 把 float 命令变成 17 字节（含 CRC）；
- `MotorData::extract_data` 把 16 字节反馈变成 float + 状态（含 CRC 检查，`correct` 标志）；
- `SerialPort::sendRecv` 完成“发 17 字节 + 收 16 字节 + 解码”；
- `SerialPort` 用 `termios`/`select` 设置 4 Mbps、8N1、非阻塞、超时；
- `.so` 是预编译的，没有 C++ 源码；换架构/glibc/编译器 ABI 时要重新验证。

**用 A 时你不需要自己实现 CRC/字节序/截断**；这些是 `.so` 的内部细节。下面列出来只为了理解/排障，不是要求你重写。

---

## 4. SDK 内部协议（理解/排障用）

### 4.1 命令帧（17 字节，小端）

| 偏移 | 类型 | 字段 | 说明 |
|---:|---|---|---|
| 0–1 | `u8[2]` | HEAD | `FE EE` |
| 2 | `u8` | mode/ID | `(status << 4) | id`；status 1=FOC |
| 3–4 | `i16` | τ | `τ_rotor × 256`，±127.99 N·m |
| 5–6 | `i16` | ω | `ω_rotor / (2π) × 256`，±804 rad/s |
| 7–10 | `i32` | θ | `θ_rotor / (2π) × 32768`，多圈 |
| 11–12 | `u16` | Kp | `Kp × 1280`，0–25.599 |
| 13–14 | `u16` | Kd | `Kd × 1280`，0–25.599 |
| 15–16 | `u16` | CRC | CRC-CCITT，初值 0，前 15 字节 |

### 4.2 反馈帧（16 字节，小端）

| 偏移 | 类型 | 字段 | 说明 |
|---:|---|---|---|
| 0–1 | `u8[2]` | HEAD | `FD EE` |
| 2 | `u8` | mode/ID | `(status << 4) | id` |
| 3–4 | `i16` | τ | `/256` |
| 5–6 | `i16` | ω | `/256 × 2π` |
| 7–10 | `i32` | θ | `/32768 × 2π`，多圈 |
| 11 | `i8` | TEMP | ℃；手册 90 ℃ 保护 |
| 12–13 | `u16` | 错误/力 | bit0–2 MError；bit3–14 force；bit15 保留 |
| 14–15 | `u16` | CRC | CRC-CCITT，初值 0，前 14 字节 |

### 4.3 增益的正确范围

SDK 的 `kp/kd` 是 **0–25.599**（发送时 ×1280），不是 0–1。手册表 1 与 `.so` 实测一致：

```text
kp=0.1   -> 128
kp=0.45  -> 575
kp=1.0   -> 1280
kp=25.599-> 32766
```

协议头注释的 `0.0-1.0` 与实现不符。旧工程的 `kp=0.45、kd=0.02` 就在这个 0–25.599 空间里。配置字段用 `kp_sdk/kd_sdk`，不要写 `kp_norm`，也不要按 N² 再换算一次。

> 官方 README 的 `kp_rotor = kp_output / r²` 是**物理增益**换算；SDK 的 `cmd.kp` 是固件系数，二者不是同一个东西。

---

## 5. 方案 A 落地

### 5.1 `third_party/unitree/` 布局

```text
third_party/unitree/
├── include/                                  # 官方头，不改
├── lib/
│   ├── libUnitreeMotorSDK_Linux64.so         # x86-64
│   └── libUnitreeMotorSDK_Arm64.so           # ARM64
├── motor_tools/
│   ├── Unitree_MotorTools_v1.2.4_arm64_Linux/
│   ├── Unitree_MotorTools_v1.2.4_x86_64_Linux/
│   └── Unitree_MotorTools_v1.2.4_arm32_Linux/   # 仅工具，无 SDK 库
├── LICENSE
└── README.md
```

- 已放入官方 commit `5b79a42d81cd69adac1367db79efdb972a898fd1` 的 `include/lib/tools/LICENSE`；不要改头文件/库/工具。
- 官方仓库的 `example/` 只作参考，不复制进 build。
- 工具会改设备状态：`swmotor` 可能使能总线电机，`swboot`/`unisp` 会改 Bootloader/固件；隔离总线、人工执行、不自动重试。

### 5.2 CMake 选库

```cmake
set(UNITREE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/third_party/unitree")
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
  set(UNITREE_SDK_LIB "${UNITREE_ROOT}/lib/libUnitreeMotorSDK_Arm64.so")
else()
  set(UNITREE_SDK_LIB "${UNITREE_ROOT}/lib/libUnitreeMotorSDK_Linux64.so")
endif()

if(QUADRUPED_BUILD_HW AND EXISTS "${UNITREE_SDK_LIB}")
  add_library(UnitreeMotorSDK SHARED IMPORTED)
  set_target_properties(UnitreeMotorSDK PROPERTIES
    IMPORTED_LOCATION "${UNITREE_SDK_LIB}"
    INTERFACE_INCLUDE_DIRECTORIES "${UNITREE_ROOT}/include")

  target_link_libraries(quadruped PUBLIC UnitreeMotorSDK)
  target_compile_definitions(quadruped PUBLIC QUADRUPED_WITH_HW=1)
endif()
```

- native 构建用 `CMAKE_SYSTEM_PROCESSOR`；交叉编译同样适用。官方 CMake 用的是 `CMAKE_HOST_SYSTEM_PROCESSOR`，交叉编译时要注意。
- 只有 `src/hardware_io.cpp` 允许 include SDK；其余算法模块看不到 `third_party/unitree`。
- RPATH 用 `$ORIGIN` 指向 `third_party/unitree/lib`，避免移动工程后找不到 `.so`。

### 5.3 `MotorBus`：一次请求-响应

SDK 是“发 17 字节 → 收 16 字节”的请求-响应，所以 `MotorBus` 不需要拆成 `read`/`write`，一个 `exchange` 更简单：

```cpp
class MotorBus {
public:
    virtual ~MotorBus() = default;
    virtual bool open(const BusConfig&) = 0;
    virtual bool exchange(const MotorCommand* cmd, MotorFeedback* fb, int n) = 0;
    virtual BusStats stats() const = 0;
    virtual void close() = 0;
};
```

- `n=2` 台架，`n=8` 整狗；
- 第一拍命令用 Damping/零；之后每拍发上一拍算好的命令，收回本拍反馈；
- `cmd_prev` 由控制循环保存；故障时下一拍发 Damping；
- `SimBus` 同样实现 `exchange`：应用命令 → `mj_step` → 填反馈；
- `FakeBus` 只放测试。

### 5.4 `UnitreeBus` 包装

```cpp
class UnitreeBus final : public MotorBus {
public:
    bool open(const BusConfig& cfg) override {
        // cfg: port, baud=4000000, timeout_us=20000, slots[0..n-1]
        try { serial_.reset(new SerialPort(cfg.port, 16, cfg.baud, cfg.timeout_us)); }
        catch (const std::exception&) { return false; }
        slots_ = cfg.slots;
        return !slots_.empty();
    }

    bool exchange(const MotorCommand* cmd, MotorFeedback* fb, int n) override {
        for (int i = 0; i < n; ++i) {
            MotorCmd c;
            c.motorType = MotorType::GO_M8010_6;
            c.id = slots_[i].id;
            c.mode = queryMotorMode(MotorType::GO_M8010_6, MotorMode::FOC);
            c.q = cmd[i].q; c.dq = cmd[i].dq; c.tau = cmd[i].tau;
            c.kp = cmd[i].kp; c.kd = cmd[i].kd;

            MotorData d;
            d.motorType = MotorType::GO_M8010_6;
            if (!serial_->sendRecv(&c, &d)) return false;
            if (!d.correct || d.motor_id != c.id || d.mode != c.mode) return false;
            if (!std::isfinite(d.q) || !std::isfinite(d.dq) || !std::isfinite(d.tau)) return false;
            if (d.merror != 0 || d.temp >= 60) return false;

            fb[i].q = d.q; fb[i].dq = d.dq; fb[i].tau = d.tau;
            fb[i].temp = d.temp; fb[i].mode = d.mode; fb[i].error = d.merror;
            fb[i].valid = true;
            fb[i].stamp_ns = now_ns();
        }
        return true;
    }
    // stats/close 略
private:
    std::unique_ptr<SerialPort> serial_;
    std::vector<MotorSlot> slots_;
};
```

要点：

- `SerialPort::sendRecv` 内部已经 `modify_data` + 读写 + `extract_data`；不要自己再拼字节。
- `d.correct` 是 CRC/帧校验结果；必须检查。
- `d.motor_id`/`mode` 必须匹配；否则可能是错帧/总线冲突。
- `q/dq/tau` 是**转子侧**；`Leg` 负责 `sign/gear/zero` 换算。减速器两侧：`q_rotor=sign*gear*q_joint`、`dq_rotor=sign*gear*dq_joint`；功率守恒给 `tau_joint=sign*gear*tau_rotor`，下发改 `tau_rotor=sign*tau_joint/gear`（力矩不能与 q/dq 用同一个乘除方向）。
- `temp >= 60` 用软件阈值；手册 90 ℃ 是保护，不要等它触发。
- `merror != 0` 立即失败；不要自动重试/自动切模式。
- 一台失败就返回 `false`，控制循环进 `Fault`，下一拍发 Damping；不要“跳过坏电机继续跑”。
- `stats` 记录每轮耗时、最大耗时、超时/CRC 错误；用于判断 8 台是否可行。

### 5.5 单腿台架/整狗怎么用

- 台架：`n=2`，`RobotModel` 只有 FL；循环 `exchange(cmd_prev, raw, 2)` → `Leg::toJoint` → `SwingTrajectory` → `LegController` → `Leg::toMotor` → `Safety` → 保存 `cmd_prev`。
- 整狗：`n=8`，`RobotModel` 4 腿；`exchange` 一次轮询 8 台；`StateEstimator`/`Fsm`/`Gait`/`BodyController` 逐步加。
- 仿真：`SimBus` 同一 `exchange`；`quadruped` 库/app 不变。
- 单腿/整狗 app 只依赖 `MotorBus`，不知道 SDK 的存在。

---

## 6. 为什么不做 B

- 当前目标就是 **x86-64 小主机 + ARM64 Orange Pi 5 Pro**，官方 `.so` 两个架构都有；A 足够。
- B 要自己实现/验证 4 Mbps 串口、CRC 初值、字节序、截断、超时/粘包；这些 SDK 已经做对。
- 没有 arm32/其他架构的当前需求；真的出现时再考虑 B。
- 如果以后要 B，协议表/测试向量都在上面，可以按“SDK 做 oracle → clean-room → 逐字节对比”的路径做；现在不做。

---

## 7. 验证顺序（A）

1. **x86-64 小主机 + Linux64 `.so`**：跑官方 `example_goM8010_6_motor` 或自己的反馈程序，确认电机 ID/模式/温度/CRC。
2. **Orange Pi 5 Pro + Arm64 `.so`**：`ldd`/官方 example；确认 glibc/ABI；再跑反馈。
3. **4 Mbps**：先用旧 FTDI USB-RS485 适配器；`stty` 读回、回环/单电机反馈；FTDI latency timer；板载 UART 作为第二步。
4. **单电机低力矩**：确认方向/符号/缩放；再做双电机。
5. **8 台轮询**：测一轮时间/抖动/丢帧；一台缺失时的 20 ms 超时对循环的影响。
6. **整狗**：M2 8 电机、M3 站立、M4 trot；每步加安全/日志。

---

## 8. 待确认

1. 先在哪块板跑 M1：Orange Pi 5 Pro 还是小主机？
2. 4 Mbps 先用 FTDI USB-RS485，还是直接板载 UART + RS485 收发器？
3. `third_party/unitree` 已放入 `include/`、`lib/`（Linux64+Arm64）、`motor_tools/`（x86_64/arm64/arm32）、`LICENSE`、`SHA256SUMS`；`example/`/`python/` 未放入。arm32 工具当前保留，若不需要可删。
4. `hardware_io.hpp`/`hardware_io.cpp` 的骨架与 CMake 已建；`MotorBus`/`UnitreeBus` 的实现由你手敲。
