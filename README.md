# quadruped_controller

五连杆并联四足的全 C++ 控制工程。目标是最终整狗：4 条腿 × 2 个主动自由度、8 台 M8010、IMU、站立/步态/状态估计。

工程接手和后续维护从 [工程知识库](docs/airead/PROJECT_OVERVIEW.md) 与 [AGENTS.md](docs/airead/AGENTS.md) 开始。当前开发与验证范围见 [CURRENT_STATUS.md](docs/airead/CURRENT_STATUS.md)。

当前按“13 文件 / 1 个可执行 / 2 个顶层模式”组织：

```text
quadruped_controller/
├── CMakeLists.txt
├── include/
│   ├── types.hpp
│   ├── config.hpp
│   ├── bus.hpp
│   ├── kinematics.hpp
│   ├── planner.hpp
│   └── controller.hpp
├── src/
│   ├── config.cpp
│   ├── unitree_bus.cpp
│   ├── sim_bus.cpp
│   ├── kinematics.cpp
│   ├── planner.cpp
│   ├── controller.cpp
│   └── main.cpp
├── models/
├── third_party/unitree/
└── docs/
```

## 运行模式

```bash
# 只实机：8 台电机摆到 CAD q=0，采 200 帧 zero，打印 C++ 赋值片段后退出
./build/bin/quadruped calib

# 重叠 Trot、Raibert 落足及局部足端阻抗
./build-sim/bin/quadruped dog --sim [--view] [--seconds 6] [--sim-speed 0.16]
./build/bin/quadruped dog --real

# MuJoCo 真值驱动的 MPC 原地站立，需要启用 OSQP
./build-sim/bin/quadruped dog --sim --mpc-stand --seconds 30

# 并行观察小跑 MPC 的接触、支撑力及力矩，局部 VMC 继续驱动小跑
./build-sim/bin/quadruped dog --sim --mpc-trot-shadow --seconds 30

# MuJoCo 小跑闭环，MPC 控制承重腿
./build-sim/bin/quadruped dog --sim --mpc-trot --seconds 30

# 同时逐拍验证仿真状态估计
./build-sim/bin/quadruped dog --sim --mpc-trot --state-shadow --seconds 30

# 仿真小跑 MPC 使用估计姿态和质心速度
./build-sim/bin/quadruped dog --sim --mpc-trot --estimated-state --seconds 30

# 仿真小跑 MPC 同时使用估计质心高度
./build-sim/bin/quadruped dog --sim --mpc-trot --estimated-state --estimated-height --seconds 30
```

- 默认 `dog` 先站立 1.0 s，随后执行重叠 Trot。摆动 0.09 s，每段四脚重叠 0.17 s，周期 0.52 s，支撑占空比约 82.7%。落足点使用计划支撑腿的编码器反馈估算前向速度，速度参考为 0.12 m/s。摆动和支撑均使用局部足端阻抗，固件 kp/kd 为零。默认步态中 IMU 与仿真基座真值用于诊断。
- 仿真中的 `--seconds` 按 MuJoCo 物理时间计，结束时 `sim done` 汇总物理时间、墙钟耗时及世界坐标净位移 `dx/dy`。`--sim-speed` 为仿真小跑指定前向速度参考，单位 m/s，也适用于 `--mpc-trot-shadow`。
- `--mpc-stand` 仅用于 MuJoCo。先用局部阻抗落地 1 s，再接入 MPC 原地站立。安装 OSQP 1.x 后，配置 CMake 时传入 `-DQUADRUPED_BUILD_MPC_SOLVER=ON -DCMAKE_PREFIX_PATH=/path/to/osqp`。[站立说明](docs/airead/ARCHITECTURE.md#mujoco-mpc-原地站立)
- `--mpc-trot-shadow` 使用同一 OSQP 配置。当前步以 MuJoCo 承重观测筛选计划支撑腿，未来步使用步态相位与 Raibert 落点。每 20 ms 求解并汇总输出。[小跑并行验证](docs/airead/TEST_REPORT.md#小跑-mpc-并行验证)
- `--mpc-trot` 使用同一求解器与接管判定，摆动腿沿用原控制。观测异常、换脚、解超龄或力矩越界时，当拍采用 VMC。[小跑闭环验证](docs/airead/TEST_REPORT.md#小跑-mpc-闭环验证)
- `--state-shadow` 可与仿真 VMC、站立 MPC、小跑 MPC 一起运行。估计器使用同步的 IMU、关节反馈和步态相位，控制器继续按所选模式运行。日志 `support_match_pct` 依次表示仅用计划相位、足端高度筛选、连续两拍确认的承重集合一致率。[状态估计验证](docs/airead/TEST_REPORT.md#仿真状态估计影子验证)
- `--estimated-state` 用于仿真小跑闭环 `--mpc-trot`。MPC 使用估计姿态、角速度和质心线速度。质心位置及足地接触来自 MuJoCo。估计失效当拍回退到 VMC，日志 `estimate_rejected` 统计此类拒绝拍数。[估计输入闭环](docs/airead/TEST_REPORT.md#小跑-mpc-估计姿态与速度闭环)
- 在 `--estimated-state` 上加 `--estimated-height`，可以用估计的质心高度参与 MPC。水平位置、足地接触位置和实际承重仍来自 MuJoCo。高度估计失效时沿用 VMC 回退。[估计高度对照](docs/airead/TEST_REPORT.md#小跑竖直估计与高度闭环)
- 仿真每拍通过 `ImuSource::latest()` 读取一次机身坐标下的 IMU，并把两帧关节反馈插值到 IMU 采样时刻。`imu_sync_ok=1` 表示本拍已得到对齐观测。传感器缺失或不兼容时，两个 IMU 状态标记均为 0，基座速度诊断和步态继续运行。
- `calib` 只允许实机；`dog` 必须二选一 `--real`/`--sim`；`--view` 只对 `--sim` 有效，需要桌面 OpenGL。
- 实机 `dog` 要求 `src/config.cpp` 的 `makeConfig()` 里 `c.calibrated = true`；`calib` 不要求。`--sim` 在内存里把它置 true。

## 配置与标定

参数不再放 YAML，全部在 `src/config.cpp` 的 `makeConfig()` 里：

- `c.calibrated`：整狗标定标志，唯一 bool；
- `c.bus.ports`：4 条 RS-485 通道；每台电机用 `port: 0..3` 绑定，每条通道 2 台；
- 每台电机有 `zero`；`calib` 打印 8 条 `c.motors[i].zero = ...;`，手工回填后把 `c.calibrated` 改 true，重新编译；
- 关节 q 限位是静态 `q_min_rad/q_max_rad`，不再有 `zero_valid/limits_valid`；
- `dog` 力矩上限 `c.safety.tau_dog_max_rotor = 2.00`（转子侧）；日志每 1 s 打印窗口内 `tau/limit`，只保留 q/foot/v/rpy/imu 状态和力矩，窗口最大值从每 200 拍统计。
- 程序不自动改源码，不自动把 `calibrated` 改 true。

M8010 转子一圈对应约 56.9° 的关节角。`calib` 采集零偏，每次上电的圈号仍依赖可信的启动姿态参考。

## 构建

需要 C++17、CMake ≥ 3.16、Eigen3。

```bash
# 普通构建：实机后端；无 MuJoCo 时 --sim 返回错误
cmake -S . -B build
cmake --build build -j2

# 仿真构建：MuJoCo + 可选 GLFW
cmake -S . -B build-sim -DMUJOCO_PATH=/home/w/opt/mujoco
cmake --build build-sim -j2
```

可执行文件：`build/bin/quadruped`、`build-sim/bin/quadruped`。

- 实机 SDK：`third_party/unitree/lib/libUnitreeMotorSDK_Linux64.so` 或 `Arm64.so`；
- 仿真模型：`models/robot/robot_sim.xml`；
- `robot_fixed.xml` 只作 q=0 运动学/标定参考，不参与运行；
- 没有测试 target；`dog --sim --view` 是主要的可视化检查手段。

## 当前代码边界

- `kinematics.*`：五连杆 FK/IK/J、`Leg` 转子↔关节映射/单圈展开；
- `planner.*`：单次摆动轨迹（dog 摆动腿使用）；
- `controller.*`：`LegController` 关节位置 + 固件 PD + `footImpedance()`；
- `bus.hpp`：`MotorBus::step` 做有限值、`kp/kd/tau` 限幅、反馈有效/温度检查；
- `main.cpp`：2 模式、8 台总线、`dog` 重叠 Trot + Raibert 落足 + 局部 VMC；
- 没有 SafetyGuard、Logger、FSM、BodyController、StateEstimator、GaitScheduler；这些到整狗阶段再按需加。

## 开发状态与路线

平地步态最初以 ±2.5 N·m 关节侧上限验证。运行模型现采用 ±4.0 N·m，旧限幅留作低力矩对照。回归结果和适用工况见 [验证记录](docs/airead/TEST_REPORT.md)。后续实机准备和控制路线见 [开发路线](docs/airead/ROADMAP.md)。

## 安全

- 没有整机主控板；PC 是最高层，软件限幅不能替代硬件急停。
- 零力矩、程序退出、Ctrl-C 都不等于机械制动。
- `dog --real` 首次落地先小力矩、低高度、人工监护。
