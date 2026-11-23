# third_party

已放入官方 SDK：`unitreerobotics/unitree_actuator_sdk`，固定 commit `5b79a42d81cd69adac1367db79efdb972a898fd1`。

```text
third_party/unitree/
├── include/                                  # 官方 C++ 接口头
├── lib/
│   ├── libUnitreeMotorSDK_Linux64.so         # x86-64
│   └── libUnitreeMotorSDK_Arm64.so           # ARM64
├── motor_tools/
│   ├── Unitree_MotorTools_v1.2.4_x86_64_Linux/
│   ├── Unitree_MotorTools_v1.2.4_arm64_Linux/
│   └── Unitree_MotorTools_v1.2.4_arm32_Linux/
├── LICENSE                                   # BSD 3-Clause
├── README.md                                 # 来源/内容/用法
└── SHA256SUMS                                # 本地复制/下载校验值
```

## 架构

- SDK 库：x86-64、ARM64；**没有 arm32 SDK 库**。
- 工具：arm32/arm64/x86-64 三套；按目标板选，**不进 build**。
- Orange Pi 5 Pro（ARM64）和小主机（x86-64）都用官方预编译库；arm32/其他架构才需要重写协议层。

## 本工程怎么用

- 只有 `src/hardware_io.cpp` include SDK；算法模块不出现 SDK 头/库。
- CMake 按 `CMAKE_SYSTEM_PROCESSOR` 选 `Arm64`/`Linux64`；检测不到库时自动关闭硬件后端。
- `hardware_io` 只包官方 SDK（`SerialPort::sendRecv`）；`MotorBus::exchange` 发上一拍命令、收本拍反馈；不做 clean-room。
- 工具（`swmotor`/`swboot`/`changeid`/`unisp`/`cancelboot`）会改变设备状态；隔离总线、人工执行、不自动重试。
- 动态库 RPATH 用 `$ORIGIN` 指向 `third_party/unitree/lib`，避免移动工程后找不到 `.so`。
- 文件完整性：`cd third_party/unitree && sha256sum -c SHA256SUMS`。
- `example/`、`python/`、`thirdparty/pybind11/` 未放入；需要时去官方仓库看。

来源/头文件/协议/`MotorBus` 包装的细节见 [unitree/README.md](unitree/README.md) 和 [../docs/unitree_sdk_说明.md](../docs/unitree_sdk_说明.md)。

## 下一步

SDK 已就位。先做 `types/config/hardware_io/logger` + `bench_main --feedback/--calib` + `test_core`；实机运行按 [../docs/工程框架.md](../docs/工程框架.md) 的 P0/P2 步骤接。
