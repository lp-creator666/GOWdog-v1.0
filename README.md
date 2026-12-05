# quadruped_controller

五连杆并联四足的全 C++ 控制工程。目标是最终整狗：4 条腿 × 2 个主动自由度、8 台 M8010、IMU、站立/步态/状态估计。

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

## 两个模式

```bash
# 只实机：8 台电机摆到 CAD q=0，采 200 帧 zero，打印 C++ 赋值片段后退出
./build/bin/quadruped calib

# 落地；重叠 Trot（duty 0.6667）+ Raibert 落足 + 局部 VMC，无 body VMC；IMU 原始采样已接入（`imuSample`），不做手写姿态滤波；只记录、不参与控制
./build-sim/bin/quadruped dog --sim [--view] [--seconds 6]
./build/bin/quadruped dog --real
```

- `dog`：`robot_sim.xml` 的 base 为自由关节，从站立高度 `0.2453 m` 开始；重叠 Trot：`t_swing=0.20 s`、`t_overlap=0.10 s`，自动得到 `period=0.60 s`、`duty=0.6667`、`T_stance=0.40 s`、`T_swing=0.20 s`；`raibert_kp` 按 `T_stance` 自动算。先四腿站 1.0 s；从重叠相中点切入，每条腿竖直权重 `w(p)=0.5*min(min(p,overlap),min(duty-p,overlap))/overlap`（站立 0.25、支撑 0.5、摆动 0），四腿权重和恒为 1，不再按 `n_stance` 平分、不再加 20 ms 低通；摆动腿用 Raibert 落点 + `SwingTrajectory`（`T_swing`）；站立 1.0 s 保留水平位置刚度，进入 Trot 后支撑腿 `kp_dog.x=0`，触地锁实际 x、不做开环后移，水平力只由 `kd_dog.x` 对 `v_des.x=-v_ref` 的速度误差产生，且按 `2w` 随竖直承重卸荷，z 用名义高度；支撑/摆动刚度分离。不调用 IK，固件 `kp=0`。没有 body VMC/姿态闭环；IMU 原始采样只记录，左右/前后漂移和 q 限位是预期风险。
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

M8010 是单圈绝对值编码器，断电后转子角只保留一圈；`2π/6.33 ≈ 56.9°` 的关节角歧义必须靠 `calib` 回零解决。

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

## 下一步

2. `dog` 重叠 Trot 已接入 Raibert 落足：`FL+RR`/`FR+RL` 交替，摆动腿按 `x_nominal+tanh前馈+kp(v-v_ref)` 落点；支撑腿触地锁实际 x，不做开环后移，水平只靠 `kd.x` 对 `v_des.x=-v_ref` 的阻尼；先四腿站 1.0 s；
3. 仍不加 body VMC；当前 `dog --sim --seconds 1` 可跑，3 s 在当前增益下会因无姿态闭环失稳；IMU 原始采样已接（`imuSample`），不做手写姿态滤波，且不参与控制，不能当作稳定行走；
4. 下一步是降维 SRBD-MPC，不用 body VMC 兜底；Raibert 资料已用于 1C，不再另起一步；
5. 实机 `calib` 采 8 台 zero 后再 `dog --real`。

## 安全

- 没有整机主控板；PC 是最高层，软件限幅不能替代硬件急停。
- 零力矩、程序退出、Ctrl-C 都不等于机械制动。
- `dog --real` 首次落地先小力矩、低高度、人工监护。
