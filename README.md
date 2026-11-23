# quadruped_controller

五连杆并联四足的全 C++ 控制框架。目标是最终整狗：4 条腿 × 2 个主动自由度、8 台 M8010、IMU、站立/步态/状态估计；单腿台架只是 `bench_main` 的一个模式，不反向影响最终结构。

> 设计见 [docs/工程框架.md](docs/工程框架.md)，SDK/方案 A 见 [docs/unitree_sdk_说明.md](docs/unitree_sdk_说明.md)。

## 当前状态

- `include/` 放头文件，`src/` 放实现，按模块同名；`src/config.cpp`（配置加载/校验）、`src/hardware_io.cpp`（MotorBus/UnitreeBus/FakeBus）、`src/logger.cpp`（二进制日志）、`src/kinematics.cpp`（FL 五连杆 FK/IK/J + Leg 转子↔关节映射）、`src/controller.cpp`（LegController joint_pos）、`src/safety.cpp`（SafetyGuard，只检查不修改命令）和 `src/planner.cpp`（SwingTrajectory 纯数学）已实现；`src/fsm.cpp` 仍是 **[TODO] 占位**。
- `apps/bench_main.cpp` 已实现 `--feedback`、`--calib`（采 200 帧 zero，打印 YAML 片段，不自动改配置；默认 FOC 自由状态，`--calib-damping` 可用 `kd_sdk` 加一点阻尼）和 `--run`（可用 `--fake` 离线跑）；`--run` 支持 `--swing`/`--dx` 做单次摆动并在终点保持；`--run --sim` 通过 `SimBus` 接 MuJoCo（`--sim-model` 默认 `models/robot/robot_sim.xml`，仅 `build-sim` 可用）。`robot_main` 仍只打印提示。`test_core` 覆盖 types/config/bus/logger/SafetyGuard/LegController；`test_kinematics` 16 个测试全部通过。
- `--no-safety` 只用于单腿悬空台架裸调：跳过标定门控和 `SafetyGuard`，但保留 `inLimits()` 检查；实机不要用。当前 `--run --sim` 的 q=0 启动瞬态会触发 `JointVelocity`，仿真可视化可先加 `--no-safety`；等仿真增益/模型稳定后再要求安全门禁通过。
- `config/robot.yaml` 已就绪（单文件，不拆标定文件）。
- `models/` 已复制；`third_party/unitree/` 已放入官方 SDK（Linux64 + Arm64 + 工具）。
- `CMakeLists.txt` 可配置/构建；Eigen 已链接，yaml-cpp/GTest/MuJoCo 检测不到时给出提示并跳过相应部分。
- 下一步：实机 `bench_main --calib` 采 zero 并手工回填 `zero_valid`；方向/关节行程仍需另测，实机 `--run` 前必须令 `zero_valid/limits_valid=true`。`--sim` 已接好，后续再补四腿浮空和落地。

## 目录

```text
quadruped_controller/
├── CMakeLists.txt
├── config/robot.yaml
├── include/
│   ├── types.hpp
│   ├── config.hpp
│   ├── hardware_io.hpp
│   ├── logger.hpp
│   ├── kinematics.hpp
│   ├── planner.hpp
│   ├── controller.hpp
│   ├── safety.hpp
│   └── fsm.hpp
├── src/
│   ├── config.cpp
│   ├── hardware_io.cpp
│   ├── logger.cpp
│   ├── kinematics.cpp
│   ├── planner.cpp
│   ├── controller.cpp
│   ├── safety.cpp
│   └── fsm.cpp
├── apps/
│   ├── bench_main.cpp            # --feedback / --calib（仅采 zero）/ --run
│   └── robot_main.cpp            # --sim / --real（待实现）
├── tests/
│   ├── test_core.cpp
│   └── test_kinematics.cpp
├── models/
├── third_party/unitree/
└── docs/
    ├── 工程框架.md
    └── unitree_sdk_说明.md
```

## 构建

```bash
cmake -S . -B build
cmake --build build -j2
```

- 需要 C++17、CMake ≥ 3.16、Eigen3。
- `yaml-cpp`/GTest 未安装时 CMake 会提示并跳过 config/测试；安装：`sudo apt install libyaml-cpp-dev libgtest-dev`。
- 实机后端使用 `third_party/unitree`；CMake 按架构选 `Linux64`/`Arm64` 的 `.so`。
- MuJoCo 可选；未安装时仿真后端关闭。
- 可执行文件在 `build/bin/`。

## 开发顺序

1. `types.hpp`、`config`、`hardware_io`、`logger`、`bench_main --feedback/--calib`、`test_core`；
2. `kinematics` + `test_kinematics`（五连杆重点）；
3. `planner`（单腿摆动）、`controller`（LegController）、`safety`（SafetyGuard）、`bench_main --run`；
4. `fsm`、`robot_main --sim/--real`、4 腿/8 电机/trot；IMU/estimator 到 M3 再加。

## 安全

- 没有整机主控板；PC 是最高层，软件安全层不能替代硬件急停。
- 零力矩、程序退出、Ctrl-C 都不等于机械制动；实机操作逐次确认，不自动重试。
