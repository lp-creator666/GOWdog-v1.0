# Unitree SDK（vendor 副本）

GO-M8010-6 官方 C++ SDK 的最小运行子集：接口头 + 预编译库 + 电机工具。**不是例程源码**；真正实现（`MotorCmd::modify_data`、`MotorData::extract_data`、`SerialPort`、CRC、query）在 `.so` 里。

## 来源

- 仓库：[unitreerobotics/unitree_actuator_sdk](https://github.com/unitreerobotics/unitree_actuator_sdk)
- 固定 commit：`5b79a42d81cd69adac1367db79efdb972a898fd1`
- 授权：[BSD 3-Clause](LICENSE)，保留官方版权及免责声明。
- `SHA256SUMS` 是本工程复制/下载时**本地计算**的校验值，不是厂家发布值；用于确认文件未被改动。

## 内容

| 路径 | 说明 |
|---|---|
| `include/` | 官方 C++ 接口头（`unitreeMotor.h`、8010/A1B1 协议、`SerialPort`、`IOPort`、`errorClass`、CRC） |
| `lib/libUnitreeMotorSDK_Linux64.so` | x86-64 预编译实现 |
| `lib/libUnitreeMotorSDK_Arm64.so` | ARM64 预编译实现 |
| `motor_tools/Unitree_MotorTools_v1.2.4_x86_64_Linux/` | x86-64 工具（`swmotor`/`swboot`/`changeid`/`unisp`/`cancelboot`） |
| `motor_tools/Unitree_MotorTools_v1.2.4_arm64_Linux/` | ARM64 工具 |
| `motor_tools/Unitree_MotorTools_v1.2.4_arm32_Linux/` | ARM32 工具（只有工具，没有 arm32 SDK 库） |
| `LICENSE` | BSD 3-Clause |

**没有** `example/`、`python/`、`thirdparty/pybind11/`；这些不参与运行，需要时去官方仓库看。

## 架构

- SDK 库：x86-64、ARM64；**没有 arm32 SDK 库**。
- 工具：arm32/arm64/x86-64 三套；按目标板选。
- `CMakeLists.txt` 在 `aarch64` 上选 `Arm64.so`，否则 `Linux64.so`。
- `.so` 是预编译二进制，依赖目标板的 glibc/ABI；换发行版/架构要先确认能加载。

## 本工程怎么用

- 只有 `src/hardware_io.cpp` include 本目录；算法模块不出现 SDK 头/库。
- CMake 按 `CMAKE_SYSTEM_PROCESSOR` 选库；`quadruped` 链接；RPATH 用 `$ORIGIN` 指向 `lib/`。
- `SerialPort` 用 4 Mbps、8N1、非阻塞、20 ms 超时；`sendRecv(MotorCmd*, MotorData*)` 完成发 17 字节/收 16 字节。
- `MotorData.correct` 是 CRC/帧校验；必须检查 `motor_id`、`mode`、`q/dq/tau` 有限、`merror==0`、`temp<60`。
- 工具**不进 build**：`swmotor` 可能使能同总线电机，`swboot`/`unisp` 会改 Bootloader/固件；隔离总线、人工执行、不自动重试。
- `.so` 是官方原件，不改 ABI/头文件/库；升级 SDK 时整体替换并更新 `SHA256SUMS`。

协议/增益/`MotorBus` 包装的细节见 [../../docs/unitree_sdk_说明.md](../../docs/unitree_sdk_说明.md)。

## SHA256

vendor 文件（不含本 README 和 `SHA256SUMS`）见 `SHA256SUMS`（相对本目录）。核心文件：

```text
lib/libUnitreeMotorSDK_Linux64.so  d51bc5f10cd757458ff4c34fa3bf6ecb0bb28c6c331de335aaaa527c68850c68
lib/libUnitreeMotorSDK_Arm64.so    4d91907f12b0d3fc748eba5e550c474eb84106fec12dd0ff422c2aa644b32427
LICENSE                            84aac59fd3246e3ddc49d1387644e8fcf43b0def4f0b9fe687f372e90446df2d
```

核对：

```bash
cd third_party/unitree
sha256sum -c SHA256SUMS
```
