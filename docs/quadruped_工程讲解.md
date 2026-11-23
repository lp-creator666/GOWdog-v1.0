 quadruped_controller 工程讲解

> 对象：`/home/w/桌面/gow_dog/quadruped_controller`
> 版本：截至 2026-11-15 的当前代码
> 目标：把现在这套单腿工程从头到尾讲清楚，方便你自己读代码、改代码、准备整狗。

---

## 0. 一分钟总览

这是一套五连杆并联四足机器狗的控制框架。最终目标是 **4 条腿 × 2 个主动自由度 = 8 台 Unitree GO-M8010-6**，加 IMU，做站立、trot、状态估计和整狗控制。

现在完成的是 **单腿台架** 部分：

- 配置读取与校验；
- 官方 SDK 的电机总线封装；
- 二进制日志；
- 单腿五连杆 FK / IK / 雅可比；
- 转子空间 ↔ 关节空间映射；
- 关节位置控制（固件 PD）；
- 安全门卫；
- 单次摆动轨迹；
- `bench_main` 的 `--feedback` / `--run` / `--swing` 三种离线/实机入口。

当前数据流可以记成下面这张图：

```text
config/robot.yaml
        │
        ▼
   RobotConfig
        │
        ├──────────────┐
        ▼              ▼
   MotorBus        LegKinematics
   （Unitree/Fake）    （FK/IK/J）
        │              │
        ▼              ▼
 MotorFeedback ──► Leg::update ──► LegState（joint + foot）
        │                              │
        │                              ├──► Logger（目前只记 MotorFeedback）
        │                              │
        │                              ▼
        │                    SwingTrajectory
        │                     （foot_des）
        │                              │
        │                              ▼
        │                    LegKinematics::ik
        │                     （q_target）
        │                              │
        │                              ▼
        │                    LegController::jointPos
        │                     （JointCommand）
        │                              │
        │                              ▼
        │                    Leg::toMotor
        │                     （MotorCommand，转子侧）
        │                              │
        │                    applyFirmwareGains
        │                     （kp_sdk/kd_sdk）
        │                              │
        │                              ▼
        │                       SafetyGuard
        │                              │
        └──────────────────────────────┘
                 MotorBus::exchange
```

一句话：**上层只和“关节/足端”打交道，底层只和“转子/电机”打交道，中间由 `Leg` 完成换算。**

---

## 1. 工程目标与边界

### 1.1 最终目标

- 4 条腿，每条腿 2 个主动关节（前后两台电机同轴布置）；
- 每条腿是一个平面五连杆：两根大腿（曲柄）+ 两根小腿（连杆）+ 机身；
- 没有髋外展自由度，所以单腿是 2-DOF 平面机构；
- 足端在小腿末端，通过被动膝关节形成闭链；
- 8 台 M8010，RS485 半双工，4 Mbps；
- 最终有 IMU，做机身姿态/角速度；
- 最终要站立、trot、状态估计、安全保护；
- 单腿台架只是 `bench_main` 的一个模式，**不能反向污染最终整狗框架**。

### 1.2 设计原则

1. **一个配置文件**：`config/robot.yaml`，不拆成 `calib.yaml`、`gait.yaml` 等。
2. **头文件和实现分离**：`include/*.hpp`、`src/*.cpp` 同名。
3. **模块尽量少**：一个 `quadruped` 静态库，两个 app，两个测试。
4. **能用简单方案就不上复杂方案**：单腿阶段不做 FSM、BodyController、StateEstimator、MuJoCo 桥接。
5. **实机安全优先**：没有整机主控板，PC 是最高层，软件安全层不能替代硬件急停。
6. **官方 SDK**：只封装 `third_party/unitree` 里的官方库，不做 clean-room 协议重写。

### 1.3 当前边界

现在只接了 **FL 一条腿的两台电机**：

- `config/robot.yaml` 里已经有四条腿的几何参数；
- `motors:` 里只有 FL 的 slot 0/1；
- 其余 6 台电机、整狗 `RobotModel`、步态、机身控制、IMU 都还没接。

所以现在跑的是“单腿 + 两台电机 + 假总线/真总线”的工程，不是整狗。

---

## 2. 目录、构建与入口

### 2.1 目录

```text
quadruped_controller/
├── CMakeLists.txt
├── config/
│   └── robot.yaml              # 唯一配置
├── include/
│   ├── types.hpp               # 基础类型/单位/枚举
│   ├── config.hpp              # 配置结构体
│   ├── hardware_io.hpp         # MotorBus 抽象
│   ├── logger.hpp              # 二进制日志
│   ├── kinematics.hpp          # 五连杆 + Leg 映射
│   ├── planner.hpp             # SwingTrajectory
│   ├── controller.hpp          # LegController（纯控制律）
│   ├── safety.hpp              # SafetyGuard（纯安全检查）
│   └── fsm.hpp                 # [TODO] 预留
├── src/
│   ├── config.cpp
│   ├── hardware_io.cpp
│   ├── logger.cpp
│   ├── kinematics.cpp
│   ├── planner.cpp
│   ├── controller.cpp
│   ├── safety.cpp
│   └── fsm.cpp                 # [TODO] 占位
├── apps/
│   ├── bench_main.cpp          # 单腿台架入口
│   └── robot_main.cpp          # [TODO] 整狗入口
├── tests/
│   ├── test_core.cpp
│   └── test_kinematics.cpp
├── models/                     # MJCF/网格
├── third_party/unitree/        # 官方 SDK 头文件 + .so + 工具
└── docs/
    ├── 工程框架.md
    └── unitree_sdk_说明.md
```

### 2.2 CMake 目标

`CMakeLists.txt` 生成：

- `quadruped`：静态库，包含 `config/hardware_io/logger/kinematics/planner/controller/fsm`；
- `bench_main`：单腿入口；
- `robot_main`：整狗入口（目前是提示）；
- `test_core`：类型/配置/总线/日志/SafetyGuard/LegController；
- `test_kinematics`：五连杆 + Leg 映射 + SwingTrajectory。

构建选项：

| 选项 | 默认 | 作用 |
|---|---|---|
| `QUADRUPED_BUILD_HW` | ON | 是否链接 Unitree SDK |
| `QUADRUPED_BUILD_SIM` | ON | 是否找 MuJoCo（目前只找，不使用） |
| `QUADRUPED_BUILD_TESTS` | ON | 是否构建 GTest |

SDK 的库按架构选择：

- x86-64：`third_party/unitree/lib/libUnitreeMotorSDK_Linux64.so`
- ARM64：`third_party/unitree/lib/libUnitreeMotorSDK_Arm64.so`

### 2.3 构建与测试

```bash
cd /home/w/桌面/gow_dog/quadruped_controller

cmake -S . -B build
cmake --build build -j2
ctest --test-dir build --output-on-failure
```

可执行文件在 `build/bin/`。

常用离线命令：

```bash
# 只收反馈，发零力矩
./build/bin/bench_main --feedback --fake --seconds 1

# 关节保持 q=0
./build/bin/bench_main --run --fake --seconds 1

# 单次摆动，沿 x 走 6 cm
./build/bin/bench_main --run --fake --swing --dx 0.06 --seconds 5
```

`--fake` 使用 `FakeBus`，不需要串口和电机。

---

## 3. 基础类型与单位（types.hpp）

这是整个工程最容易被忽略、但最容易出错的一层。

### 3.1 三个空间

| 空间 | 变量 | 单位 | 说明 |
|---|---|---|---|
| 转子/电机空间 | `MotorCommand.q/dq/tau`、`MotorFeedback.q/dq/tau` | rad、rad/s、N·m | SDK 直接收发；`tau` 是转子侧 |
| 关节空间 | `JointState.q/dq/tau`、`JointCommand.q_des/dq_des/tau_ff` | rad、rad/s、N·m | 上层控制用；`tau_ff` 是关节侧 |
| 足端/任务空间 | `LegState.foot`、`LegTarget.foot` | m、m/s | 腿平面 `(x,z)`，相对髋轴 |

### 3.2 关键结构体

- `MotorCommand`：发给电机的转子侧命令；
  - `q/dq/tau` 是转子侧；
  - `kp/kd` 是固件系数，范围 0–25.599，发送时 SDK 内部乘 1280。
- `MotorFeedback`：电机反馈；
  - `valid` 由总线层检查 CRC/ID/mode/有限值；
  - `mode`：0 brake、1 FOC、2 calibrate；
  - `error`：电机错误码；
  - `temp`：温度。
- `JointState` / `JointCommand`：关节侧状态/指令。
- `LegState`：`joint + foot + foot_vel + contact + valid`。
- `LegTarget` / `LegCommand`：整狗层的腿部目标/命令（目前未用）。
- `RobotState` / `RobotCommand`：整狗状态/命令（目前未用）。
- `GaitParams`：步态参数（预留）。
- `BodySetpoint`：机身高度/速度/偏航/姿态目标（预留）。
- `SafetyReport`：`level + code`。

### 3.3 枚举

- `LegId`：`FL/FR/RL/RR`。
- `ControlMode`：`JointPos/FootImpedance/FootForce/Damping`。
  - 这是“腿控制器策略”，不是电机固件的模式。
  - 目前只实现 `JointPos`。
- `Mode`：`Idle/Stand/Trot/Fault`，四腿 FSM 预留，目前没有使用。
- `SafetyLevel`：`Ok/Clamped/Fault`；目前 `SafetyGuard` 只返回 `Ok/Fault`，`Clamped` 预留。

### 3.4 单位约定

配置和代码里统一遵守：

- `q_min_rad/q_max_rad`、`dq_max_joint_rad_s`、`q_margin_rad`、`tau_total_max_joint`、`tracking_error_max_rad`：**关节侧**；
- `kp_sdk/kd_sdk`、`tau_ff_max_rotor`、`tau_total_max_rotor`：**转子侧**；
- `foot_kp/foot_kd`：N/m、N·s/m；
- `joint_kp/joint_kd`：N·m/rad、N·m·s/rad；
- `kp_sdk/kd_sdk` 是固件系数，不是 N·m/rad，不要拿 `joint_kp` 直接填进去。

### 3.5 容易混淆的三个符号

- `leg.axis_sign`：五连杆几何里的曲柄方向，进 FK/IK 公式；
- `motor.sign`：电机安装方向，转子→关节映射用；
- `motor.gear`：减速比，M8010 是 6.33。

这三个不是一回事。`axis_sign` 错，FK/IK 的几何分支会错；`sign` 错，关节方向会反；`gear` 错，q/dq/tau 全部比例错。

---

## 4. 配置：config/robot.yaml 与 config.cpp

### 4.1 为什么只有一个 YAML

工程要求“一个配置文件，不拆 calibration”。所以：

- 几何参数；
- 电机参数；
- 零位 `zero`；
- 软限位 `q_min/q_max`；
- 台架参数；
- 步态/控制/安全/日志；

全部在 `config/robot.yaml`。标定后回填 `zero`、`q_min/q_max`，把 `zero_valid/limits_valid` 改成 `true`。

### 4.2 加载流程

`loadConfig(path)`：

1. `YAML::LoadFile`；
2. 读 `schema_version`，只接受 1；
3. 读 `robot/bus/legs/motors/bench/planning/control/imu/safety/logging`；
4. 角度 `deg -> rad`；
5. 去重/连续性检查；
6. 调 `validate()`；
7. 返回 `RobotConfig`。

失败会抛 `ConfigError`，错误信息带路径，例如：

```text
config: legs[FL].q_min_rad: q_min_rad must be < q_max_rad
```

### 4.3 主要校验

- `num_legs` 1..4，`num_motors` 1..8；
- `mass/stand_height/loop_hz > 0`；
- `bus.baud == 4000000`；
- `bus.timeout_ms` 必须小于控制周期；
- 每条腿 `L1/L2/Lf > 0`；
- `axis_sign/fk_branch/ik_branch` 只能 ±1；
- `q_min < q_max`；
- `foot_y` 非零（右腿是负值）；
- 电机 `slot` 连续且不重复；
- 电机 `id` 0..14 且不重复；
- 同一腿的 branch 0/1 各一台；
- `kp_sdk/kd_sdk` 0..25.599，且不超过 safety 上限；
- `tau_ff_max_rotor` 不超过 `tau_total_max_rotor`；
- `bench.motor_slots` 必须正好包含同一腿的 branch 0/1；
- `bench.swing.height/duration > 0`；
- `safety.loop_deadline_ms >= 控制周期`；
- `imu.enabled` 时 `model != none`。

### 4.4 当前关键值

```yaml
robot:
  mass: 8.108
  stand_height: 0.2253
  loop_hz: 200

bus:
  baud: 4000000
  timeout_ms: 2

bench:
  leg: FL
  motor_slots: [0, 1]
  tau_ff_max_rotor: 0.05
  swing:
    height: 0.045
    duration: 2.8

control:
  leg:
    mode: joint_pos
    joint_kp: 20.0
    joint_kd: 1.0
    foot_kp: 800.0
    foot_kd: 20.0

safety:
  q_margin_rad: 0.05
  dq_max_joint_rad_s: 1.0
  tau_total_max_joint: 2.5
  tau_total_max_rotor: 0.40
  kp_sdk_max: 0.60
  kd_sdk_max: 0.02
  temp_max: 60
  tracking_error_max_rad: 0.2
  loop_deadline_ms: 10

imu:
  enabled: false
  model: none
```

### 4.5 四条腿几何

当前 YAML 的四条腿参数（`L1=0.135`、`L2=0.260`）：

| 腿 | hip_xz | Lf | alpha_deg | beta_deg | gamma_deg | axis_sign | fk_branch | ik_branch | foot_y |
|---|---|---|---|---|---|---|---|---|---|
| FL | `(0.23513, 0)` | 0.27841 | `[3.105, 166.749]` | `[-126.000, -64.145]` | -123.342 | `[1,1]` | +1 | `[1,-1]` | +0.13791 |
| FR | `(0.23538, 0)` | 0.27855 | `[3.037, 166.632]` | `[-126.110, -64.281]` | -123.446 | `[-1,-1]` | +1 | `[1,-1]` | -0.13709 |
| RL | `(-0.23537, 0)` | 0.27855 | `[176.963, 13.368]` | `[-53.890, -115.719]` | -56.554 | `[1,1]` | -1 | `[-1,1]` | +0.13709 |
| RR | `(-0.23512, 0)` | 0.27841 | `[176.894, 13.251]` | `[-54.000, -115.855]` | -56.658 | `[-1,-1]` | -1 | `[-1,1]` | -0.13791 |

注意：

- `hip_xz` 是髋轴在机身系的投影；
- `foot_y` 是整狗 IK 用的左右横向位置，不是平面五连杆的量；
- 左右腿 `foot_y` 符号相反；
- `Lf` 四条腿不是完全相同的，因为足垫安装位置有差异；
- 四条腿的 `alpha/beta/gamma` 都来自 true-MJCF 的装配姿态反算。

### 4.6 当前电机

只有 FL 两台：

```yaml
motors:
  - {slot: 0, id: 0, leg: FL, branch: 0, sign: 1,  gear: 6.33, zero: 0.0, zero_valid: false, kp_sdk: 0.45, kd_sdk: 0.02, tau_ff_max_rotor: 0.30}
  - {slot: 1, id: 1, leg: FL, branch: 1, sign: -1, gear: 6.33, zero: 0.0, zero_valid: false, kp_sdk: 0.45, kd_sdk: 0.02, tau_ff_max_rotor: 0.30}
```

- `slot`：总线/日志顺序；
- `id`：电机设备 ID；
- `branch`：0=rear，1=front；
- `sign`：电机安装方向；
- `zero`：当前占位，标定后填；
- `zero_valid: false`：还没标定；
- `kp_sdk/kd_sdk`：固件 PD 系数，0.45/0.02 是旧调试值；
- `tau_ff_max_rotor`：整狗前馈上限 0.30 N·m（转子侧）。

### 4.7 零点约定

2026-11-14 之后：

- `q = 0` = 真机 CAD 装配姿态；
- 四脚垫底面贴地；
- 髋轴离地 `0.2253 m`；
- 旧零点（大腿水平、站姿 q≈(-0.69,1.11)）已废弃。

当前 FL 在 q=0 时，fake 运行打印的足端大约在：

```text
foot ≈ (-0.018, -0.225)
```

即足端在髋轴前下方约 1.8 cm、下 22.5 cm。

### 4.8 还没标定

- `zero_valid: false`；
- `limits_valid: false`；
- `q_min/q_max` 还是 CAD 估计 ±1.57，不是实测；
- 实机 `--run` 会被 `SafetyGuard` 的 `NotCalibrated` 拒绝；
- `--fake` 和 `--no-safety` 是临时绕过，不是标定替代。

---

## 5. 硬件层：hardware_io

### 5.1 MotorBus 抽象

`include/hardware_io.hpp`：

```cpp
class MotorBus {
public:
    virtual ~MotorBus() = default;
    virtual bool open(const BusConfig&, const MotorConfig*, int n) = 0;
    virtual void close() = 0;
    virtual bool exchange(const MotorCommand*, MotorFeedback*, int n) = 0;
    virtual BusStats stats() const = 0;
};
```

设计要点：

- 一次 `exchange` 发当前命令、收当前反馈；
- 接口是**转子侧**；
- `sign/gear/zero` 的关节换算不在这里，在 `Leg` 里；
- 上层不直接 include Unitree SDK。

`BusStats` 记录：

- `exchanges`：交换次数；
- `timeouts`：超时；
- `errors`：校验/ID/mode/有限值错误；
- `last_exchange_us/max_exchange_us`：单次耗时。

### 5.2 UnitreeBus

`src/hardware_io.cpp` 里的 `UnitreeBus`：

- `std::optional<SerialPort> port_`；
- `open()` 构造 `SerialPort(port, 16, baud, timeout_ms*1000)`；
- `queryMotorMode(GO_M8010_6, FOC)` 得到 FOC 模式；
- 每台电机 `sendRecv` 一帧；
- 反馈有效性检查：
  - `ok`（sendRecv 成功）；
  - `d.correct`；
  - `d.motor_id == cfg.id`；
  - `d.mode == c.mode`；
  - q/dq/tau 有限；
  - `d.merror == 0`；
- 失败时把后续反馈清零并 break；
- `close()` 对每台电机发一帧零力矩/零增益，然后 `port_.reset()`；
- 析构自动 `close()`。

注意：

- `close()` 发的是 **零力矩**，不是机械制动；
- 程序退出、Ctrl-C、断电都不等于刹车；
- 没有整机主控板，PC 是最高层。

### 5.3 FakeBus 与 UnavailableBus

- `FakeBus`：`fb.q = cmd.q`、`fb.dq = cmd.dq`、`fb.tau = cmd.tau`，`temp=25`、`mode=1`、`valid=true`。
  - 它只证明“代码链路能跑”，不证明动力学、接触、编码器、串口。
- `UnavailableBus`：不编译硬件后端时使用，`open()` 返回 false。
- `makeUnitreeBus()`/`makeFakeBus()`：工厂。

### 5.4 M8010 的关键参数

- 减速比 `G = 6.33`；
- RS485 半双工，4 Mbps，8N1；
- 命令 17 字节，反馈 16 字节；
- 单圈转子编码器；
- 断电后绝对角有 `2π/6.33 ≈ 56.9°` 的关节角歧义；
- 必须回零/标定，不能靠上电读数猜；
- `kp_sdk/kd_sdk` 范围 0–25.599，SDK 发送时乘 1280；
- `tau` 是转子侧；
- 官方库提供 Linux64 和 Arm64，没有 arm32；
- `third_party/unitree/motor_tools/` 有 x86_64/arm64/arm32 工具。

### 5.5 CMake 与 SDK

- `QUADRUPED_BUILD_HW=ON` 且找到 `.so` 时：
  - 定义 `QUADRUPED_WITH_HW=1`；
  - `hardware_io.cpp` 是唯一 include SDK 的 TU；
- 未找到时：
  - `makeUnitreeBus()` 返回 `UnavailableBus`；
  - 仍可 `--fake` 离线跑。

---

## 6. 日志：logger

### 6.1 文件格式

`logs/feedback.bin` 或 `logs/run.bin`：

```text
[LogHeader][LogRecord][LogRecord]...
```

`LogHeader`：

- `magic[8] = "QDLOG001"`；
- `version = 1`；
- `record_bytes = sizeof(LogRecord)`；
- `n_motors`；
- `loop_hz`；
- `start_ns`。

`LogRecord`：

- `t_ns`：相对 `start_ns` 的纳秒；
- `seq`：周期序号；
- `n`：电机数；
- `valid_mask`：每台电机有效位；
- `fb[kMaxMotors]`：原始 `MotorFeedback`。

### 6.2 写入策略

- 固定长度记录，直接二进制写；
- 每 200 条 flush 一次；
- `close()` flush + close；
- 析构自动 `close()`；
- `static_assert` 保证 header/record 可平凡复制。

### 6.3 当前限制

只记录 `MotorFeedback`，没有：

- 关节 q/dq/tau；
- 足端位置/速度；
- `JointCommand`；
- `SafetyCode`；
- `mode`；
- `dt`。

实机摆动调试时，这些信息很重要，后续要扩展。现在先用 `--feedback` 的原始反馈 + 终端打印。

---

## 7. 运动学：五连杆、FK/IK/J、Leg 映射

这是工程的核心。

### 7.1 机构

单腿平面五连杆：

- 机身 + 两根大腿（L1）+ 两根小腿（L2）构成闭链；
- 两个主动关节在髋轴 H，同轴布置；
- 两个被动膝关节在 K0/K1；
- 两条小腿在 C 点相交；
- 足端 F 在 rear 小腿上，距 K0 为 Lf；
- 没有髋外展。

代码约定：

- `H = (0,0)`，腿平面坐标；
- `K0` = rear 大腿端点，`K1` = front 大腿端点；
- `C` = 两小腿闭链交点；
- `F` = 足端；
- `alpha/beta/gamma` 是零位几何角；
- `axis_sign` 是曲柄方向；
- `fk_branch` 选 C 的上下解；
- `ik_branch` 选 K0/K1 的解。

### 7.2 FK

输入关节角 `q = (q0,q1)`：

```text
θ_i = α_i - s_i * q_i          s_i = axis_sign[i]
K_i = H + L1 * u(θ_i)          u(θ) = (cosθ, sinθ)
```

两条小腿等长 L2，C 是两圆交点：

```text
e = (K1 - K0) / D
n = (-e_y, e_x)
C = (K0 + K1)/2 + σ * h * n    σ = fk_branch
```

其中：

```text
D = |K1 - K0|
x = (L2² - L2² + D²) / (2D) = D/2
h = sqrt(L2² - x²)
```

然后：

```text
ψ_i = atan2(C - K_i)            // 小腿绝对极角
q_passive_i = s_i*(β_i - ψ_i) - q_i
δ = γ - β_0
F = K0 + Lf * u(ψ_0 + δ)
```

`LegKinematicsState` 输出：

- `knee = C`；
- `passive_q`；
- `foot = F`；
- `valid`。

代码位置：`src/kinematics.cpp` 的 `LegKinematics::fk()`。

### 7.3 IK

输入足端 `F`，输出 `q`：

```text
K0 = circleIntersect(H, L1, F, Lf, ik_branch[0])
φ = atan2(F - K0)
ψ0 = φ - δ
C = K0 + L2 * u(ψ0)
K1 = circleIntersect(H, L1, C, L2, ik_branch[1])
θ_i = atan2(K_i)
q_i = s_i * (α_i - θ_i)        // 再 remainder 到 [-π,π]
```

要点：

- `δ = γ - β0`，不是 `β1`；
- C 不在 K0→F 直线上，必须先由 `ψ0 = φ - δ` 求；
- `ik_branch` 的顺序是 `[K0 分支, K1 分支]`；
- `atan2(z,x)` 顺序不能反；
- 失败时不修改 `q`；
- IK 不查软限位，调用方用 `inLimits()` 查。

代码位置：`src/kinematics.cpp` 的 `LegKinematics::ik()`。

### 7.4 雅可比

`LegKinematics::jacobian(q, J)`：

- 对闭链约束做隐式微分；
- 输出 2×2 有效雅可比；
- 满足 `tau = J^T * F`；
- 奇异/非法 q 返回 false，J 清零。

`Leg::update()` 里：

```text
foot_vel = J * dq
```

如果 J 失败，`foot_vel` 保持 0，但 `state.valid` 仍可能为 true。

测试：

- `JacobianFlFiniteDifference`：解析 J 对 FK 中心差分，误差 < 1e-6；
- `JacobianFlRejectsInvalidQ`：q 超范围/NaN，返回 false 且 J 清零。

### 7.5 Leg：转子 ↔ 关节

`Leg` 是 `kinematics` 模块里的“硬件映射层”。

#### q / dq

```text
q_rotor = zero + sign * gear * q_joint
q_joint = sign * remainder(q_rotor - zero, 2π) / gear
```

#### tau

功率守恒：

```text
tau_joint * dq_joint = tau_rotor * dq_rotor
dq_rotor = sign * gear * dq_joint
=> tau_joint = sign * gear * tau_rotor
=> tau_rotor = sign * tau_joint / gear
```

代码：

- `Leg::update()`：`out.joint.tau = sign * fb.tau * gear`；
- `Leg::toMotor()`：`out.tau = sign * cmd.tau_ff / gear`。

**注意：q/dq 和 tau 的乘除方向不同。** 这是之前修过的一个真实 bug。

#### `toMotor`

只写：

- `q`（转子目标）；
- `dq`（转子目标速度）；
- `tau`（转子前馈）；

不写 `kp/kd`，由 `LegController::applyFirmwareGains()` 填。

#### `update`

1. 检查两台反馈 `valid` 和 q/dq/tau 有限；
2. `unwrap` 单圈展开；
3. 转子→关节 q/dq/tau；
4. FK；
5. 填 `foot`；
6. 若 J 成功，填 `foot_vel`；
7. `valid = true`。

#### 单圈展开

`unwrap`：

- 第一次：取离 `zero` 最近的等价角；
- 之后：用 `remainder(raw - u, 2π)` 累加。

M8010 单圈编码器，减速比 6.33，关节侧半圈约：

```text
2π / 6.33 / 2 ≈ 0.496 rad ≈ 28.4°
```

所以上电第一次读数可能差一圈；必须靠 `setJointReference()` / 回零/标定。

`bench_main --fake` 会：

```text
leg.setJointReference(Vec2::Zero())
```

把展开参考设为 q=0。

#### zero/limits 门控

- `Leg::zeroValid()`：两台 `zero_valid`；
- `Leg::limitsValid()`：`leg.limits_valid`；
- `SafetyGuard` 先查这两个；
- `--fake`/`--no-safety` 临时绕过；
- 实机 `--run` 不得绕过。

### 7.6 当前数值直觉

- L1 = 0.135 m；
- L2 = 0.260 m；
- Lf ≈ 0.2784 m；
- 站立髋高 0.2253 m；
- q=0 足端约 `(-0.018, -0.225)`；
- 摆动抬腿 0.045 m，单次 2.8 s；
- FL 的 `Lf` 和 FR/RL/RR 略有不同，不能共用一套几何。

### 7.7 测试覆盖

`test_kinematics` 16 个：

- FL 几何；
- FK 零位；
- IK 零位；
- IK 往返；
- IK 不可达；
- J 有限差分；
- J 非法 q；
- Leg 映射往返；
- Leg 错误 branch 顺序；
- `toMotor` 保留 kp/kd；
- `update`；
- 非法反馈；
- SwingTrajectory 3 个。

目前只覆盖 FL，四腿 FK/IK/J 测试按你的要求暂缓。

---

## 8. 控制器与安全：LegController 与 SafetyGuard

> 2026-11-15 已拆分：`controller.*` 只保留 `LegController`；`SafetyGuard` 在 `safety.*`，检查逻辑和 15 个错误码不变。

### 8.1 LegController

当前只有 `jointPos`：

```cpp
void LegController::jointPos(const Vec2& q_des, JointCommand& out) const {
    out.q_des = q_des;
    out.dq_des.setZero();
    out.tau_ff.setZero();
}
```

然后：

```cpp
void LegController::applyFirmwareGains(std::array<MotorCommand, 2>& out) const {
    if (cfg_.mode != ControlMode::JointPos) return;
    for (int i = 0; i < 2; ++i) {
        out[i].kp = static_cast<float>(motors_[i].kp_sdk);
        out[i].kd = static_cast<float>(motors_[i].kd_sdk);
    }
}
```

含义：

- 位置闭环在电机固件里做；
- 上位机只给 `q_des`、`dq_des=0`、`tau_ff=0`；
- `kp_sdk/kd_sdk` 是固件系数；
- **没有**再用 `joint_kp/joint_kd` 做软件 PD；
- 避免固件 PD + 软件 PD 双闭环。

`joint_kp/joint_kd/foot_kp/foot_kd` 目前只是配置，没有参与 `jointPos`。将来做软件 PD、足端阻抗时才用。

### 8.2 SafetyGuard

`SafetyGuard::check(state, feedback, joint_cmd, motor_cmd, now_ns)` 是最后一道门，只报告，不修改命令。

检查顺序：

1. **标定门控**：`limits_valid` + 两台 `zero_valid`，否则 `NotCalibrated`；
2. **循环超时**：第一次只建基线；之后 `now - last > loop_deadline_ms` 返回 `Timeout`；
3. **原始反馈**：
   - `valid`；
   - q/dq/tau 有限；
   - `mode == 1`（FOC）；
   - `error == 0`；
   - `temp <= temp_max`；
4. **关节状态**：
   - `state.valid`；
   - q/dq/tau 有限；
   - q 在 `q_min + margin .. q_max - margin`；
   - `|dq| <= dq_max`；
   - `|tau| <= tau_total_max_joint` 且 `<= tau_total_max_rotor * gear`；
5. **关节指令**：
   - q_des/dq_des/tau_ff 有限；
   - q_des 软限位；
   - dq_des 限速；
   - tau_ff 双限；
6. **转子指令**：
   - q/dq/tau/kp/kd 有限；
   - kp/kd 0..上限；
   - 转子 dq 限速；
   - 转子 tau 上限；
7. **跟踪误差**：最后查 `|q_des - q| > tracking_error_max_rad`。

故障码：

- `NotCalibrated`；
- `FeedbackInvalid`；
- `FeedbackMode`；
- `FeedbackError`；
- `OverTemperature`；
- `StateInvalid`；
- `JointLimit`；
- `JointVelocity`；
- `JointTorque`；
- `TrackingError`；
- `CommandInvalid`；
- `MotorCommandInvalid`；
- `MotorGain`；
- `Timeout`；
- `Ok`。

### 8.3 安全语义

- `SafetyGuard` 不自动回零、不重试；
- 发现故障，`bench_main` 停止循环，发一帧零力矩，关闭总线；
- `--no-safety` 会跳过标定门控和 SafetyGuard，只保留 `Leg::update` 与 `inLimits`；
- **实机不要用 `--no-safety`**。

---

## 9. 摆动轨迹：planner

### 9.1 单次摆动

`SwingTrajectory` 只做一次从起点到终点的摆动，不是连续步态。

API：

```cpp
bool start(const Vec2& start, const Vec2& end,
           double height, double duration);
bool sample(double t, Vec2& foot, Vec2& foot_vel) const;
bool done(double t) const;
double duration() const;
```

约束：

- `start/end` 有限；
- `duration > 0`；
- `height >= 0`；
- `end.y() == start.y()`（同高）；
- 校验通过后才写成员，失败不改内部状态。

### 9.2 摆线轨迹

归一化时间：

```text
s = t / T
```

水平：

```text
x(s) = x0 + dx * (s - sin(2πs)/(2π))
vx(s) = dx * (1 - cos(2πs)) / T
```

垂直：

```text
z(s) = z0 + h * (1 - cos(2πs))/2
vz(s) = h * π * sin(2πs) / T
```

性质：

- `s=0`：`x=x0,z=z0,vx=0,vz=0`；
- `s=1`：`x=x0+dx,z=z0,vx=0,vz=0`；
- 最高点在 `s=0.5`，`z=z0+h`；
- 两端速度为零，适合起落。

### 9.3 为什么不用 Bezier

- 摆线直接有解析位置/速度，参数少；
- 三次 Bezier 控制点不够同时满足两端零速度 + 抬腿；
- 要满足这些边界，至少五次；
- 目前主方案摆线，备选最小 jerk；
- 没有加入 Bezier 实现。

### 9.4 测试

- 端点/最高点/速度；
- 速度对有限差分；
- 非法参数和 `done()`。

---

## 10. bench_main：单腿入口

### 10.1 CLI

```text
--feedback        只收反馈，发零力矩
--run             关节控制/摆动
--fake            使用 FakeBus，不需要硬件
--swing           单次摆动（必须配合 --run）
--dx M            摆动水平位移，默认 0
--no-safety       跳过标定门控和 SafetyGuard（仅台架裸调）
--config PATH     配置文件，默认 config/robot.yaml
--port DEV        覆盖串口
--seconds N       运行时长
--help
```

约束：

- `--feedback` 和 `--run` 必须二选一；
- `--swing` 必须配合 `--run`；
- `--no-safety` 必须配合 `--run`；
- `--seconds > 0`；
- `--swing` 时 `--seconds > bench.swing.duration`。

### 10.2 `--feedback` 流程

1. `loadConfig`；
2. 从 `bench.motor_slots` 取两台电机；
3. `makeUnitreeBus()` 或 `makeFakeBus()`；
4. `open`；
5. `Logger::open(logs/feedback.bin, 2, loop_hz)`；
6. 200 Hz 循环：
   - `exchange`；
   - 写日志；
   - 每 200 拍打印；
   - `sleep_until`；
7. 结束关闭日志/总线。

它不经过 `Leg`，也不经过 SafetyGuard；是纯反馈采集。

### 10.3 `--run` 流程

1. 取 FL 配置和两台电机；
2. `--fake`/`--no-safety` 临时置 `limits_valid/zero_valid`；
   - `--fake` 还把 `zero=0`；
3. 检查标定门控（非 fake/no-safety）；
4. 构造 `Leg`；
5. `--fake` 时 `setJointReference(0)`；
6. 构造 `LegController`、`SafetyGuard`；
7. `open` 总线、`open` 日志 `logs/run.bin`；
8. 首拍准备 q0 命令；
9. 200 Hz 循环：
   - `exchange`；
   - `Leg::update`；
   - 写日志；
   - 若 `--swing`：第一拍 `start=state.foot`、`end=start+(dx,0)`、终点 IK 得 `q_hold`；之后按实测时间 `sample -> ik -> inLimits -> q_target`；结束后 `q_target=q_hold`；
   - `LegController::jointPos`；
   - `Leg::toMotor`；
   - `applyFirmwareGains`；
   - `SafetyGuard::check`（除非 `--no-safety`）；
   - 打印；
10. 退出前发零力矩/零增益；
11. 关闭日志/总线。

### 10.4 `--fake` 的真实含义

`FakeBus` 是“理想回环”：

- 电机反馈 q = 指令 q；
- dq = 指令 dq；
- tau = 指令 tau；
- 没有动力学、摩擦、重力、接触、编码器误差、串口延迟。

所以：

- `--fake` 通过，只说明代码链路通；
- 不说明实机能站、能摆、能跟踪；
- 摆动的“终点足端”只是 FK 算出来的，不是真实接触。

### 10.5 `RateLoop`

- 用 `steady_clock`；
- `period = 1/loop_hz`；
- `sleep_until`；
- 超时计数 `overruns`；
- 结束时打印实际 Hz。

200 Hz 时，周期 5 ms；`bus.timeout_ms=2` 必须小于 5 ms。

### 10.6 日志

- `--feedback`：`logs/feedback.bin`；
- `--run`：`logs/run.bin`；
- 当前只记录 `MotorFeedback`；
- 每 200 条 flush。

---

## 11. 测试与验证

### 11.1 test_core

22 个测试：

- 基础：`Core/ Types/ Config/ Logger/ Bus` 5 个；
- `Safety.*` 16 个：未标定、反馈无效、非 FOC、电机错误、过温、关节限位、速度、力矩、跟踪误差、kp 超限、转子力矩、命令 NaN、超时、reset；
- `LegController.JointPosAndFirmwareGains` 1 个。

覆盖了：

- 配置读取；
- 日志 round-trip；
- FakeBus；
- SafetyGuard 的每个故障分支；
- LegController 只给 q_des/dq_des/tau_ff=0，并填固件增益。

### 11.2 test_kinematics

16 个测试，见 7.7。

### 11.3 手工验证

```bash
ctest --test-dir build --output-on-failure

./build/bin/bench_main --feedback --fake --seconds 1
./build/bin/bench_main --run --fake --seconds 1
./build/bin/bench_main --run --fake --swing --dx 0.06 --seconds 5
```

`--run --fake --swing --dx 0.06` 的终点足端大约 `(0.042, -0.225)`，与起点相比 x 增加约 6 cm。

### 11.4 测试的边界

- 没有 `bench_main` 的单元测试；
- `--calib` 只有 `--fake` 手工验证，没有自动化测试；
- 没有真实串口/电机测试；
- 没有动力学/接触测试；
- 四腿 FK/IK/J 测试未做。

---

## 12. 当前完成度与缺口

### 12.1 已完成

| 模块 | 状态 |
|---|---|
| `types/config` | 完成 |
| `hardware_io`（Unitree/Fake/Unavailable） | 完成，未实机验证 |
| `logger` | 完成，只记 raw feedback |
| `kinematics` FK/IK/J | 完成，FL |
| `Leg` 映射 | 完成 |
| `SafetyGuard` | 完成 |
| `LegController joint_pos` | 完成，固件 PD |
| `SwingTrajectory` | 完成，单次摆动 |
| `bench_main --feedback/--calib/--run/--swing` | 完成；`--calib` 只采 zero，方向/行程未做；fake 可跑 |
| `test_core/test_kinematics` | 通过 |
| `robot_main/fsm` | 未实现 |

### 12.2 整狗前还缺

1. **`bench_main --calib`**：已能采 200 帧 zero 并打印 YAML；还缺方向/关节行程，需实机回填 `zero_valid/limits_valid`；
2. **实机单腿验证**：`--feedback` 真总线、`--run` q=0 保持、小幅度慢摆、完整摆动；
3. **logger 扩展**：joint/foot/command/safety/mode/dt；
4. **测试补强**：calib、bench 集成、异常组合、四腿（可后置）；
5. **足端阻抗/力/阻尼**：`LegController` 目前只有 `jointPos`，可按需要后置；
6. **四腿/整狗**：`RobotModel`、8 电机、FSM、BodyController、StateEstimator、IMU、trot、`robot_main`、MuJoCo/SimBus。

### 12.3 硬阻塞

- 没有标定，实机 `--run` 会被 `NotCalibrated` 拒绝；
- 没有适配器/电机，不能做真实总线验证；
- `--no-safety` 不是解决方案，只是台架裸调。

---

## 13. 建议的阅读顺序

如果从零读这套代码，建议：

1. `include/types.hpp`：先分清转子/关节/足端；
2. `config/robot.yaml` + `include/config.hpp` + `src/config.cpp`：知道配置怎么变成结构体；
3. `include/hardware_io.hpp` + `src/hardware_io.cpp`：知道一帧怎么收发；
4. `include/logger.hpp` + `src/logger.cpp`：知道日志格式；
5. `include/kinematics.hpp` + `src/kinematics.cpp`：先看 `LegKinematics::fk/ik/jacobian`，再看 `Leg`；
6. `include/controller.hpp` + `src/controller.cpp`：看 `LegController`；`include/safety.hpp` + `src/safety.cpp`：看 `SafetyGuard`；
7. `include/planner.hpp` + `src/planner.cpp`：摆动数学；
8. `apps/bench_main.cpp`：把上面串起来；
9. `tests/test_kinematics.cpp`、`tests/test_core.cpp`：看边界条件。

### 13.1 建议的动手练习

1. 用 `--fake` 跑 `--feedback`，用 `xxd` 看日志头 `QDLOG001`；
2. 跑 `--run --fake`，观察 `q`、`q_des`、`foot` 打印；
3. 跑 `--run --fake --swing --dx 0.06`，观察摆动中足端 x/z 变化；
4. 在纸上用 FL 参数算 q=0 的 K0/K1/C/F，和终端打印对照；
5. 把 `bench.swing.height` 改成 0.06，观察 IK 是否仍可达；
6. 给 `SwingTrajectory` 加一个测试：`height=0` 时 z 恒等于起点；
7. 给 `SafetyGuard` 加一个测试：`motor_cmd.kp=NaN` 必须报 `MotorCommandInvalid`。

注意：第 5～7 条是练习，改代码前先自己确认；实机不要直接试。

---

## 14. 整狗拓展

这一节只讲方向，不是现在要写的代码。

### 14.1 四腿模型

整狗需要：

- `RobotModel`：4 个 `Leg`；
- 每条腿 2 台电机，共 8 台；
- 每腿有 `hip_xz/foot_y`；
- 关节空间和机身空间之间加机身位姿/速度；
- 足端从“腿平面”变成“机身系/世界系”。

### 14.2 步态

`planning.gait` 已经预留：

```yaml
period: 0.5
duty: 0.5
lift: 0.04
stride: 0.06
leg_order: [FL, FR, RL, RR]
phase_offset: [0.0, 0.5, 0.5, 0.0]
```

trot 的相位：

- FL 和 RR 同相；
- FR 和 RL 反相；
- duty 0.5 表示一半支撑、一半摆动。

整狗需要：

- `GaitScheduler`：给每条腿分配 phase；
- `FootholdPlanner`：落脚点；
- 每条腿的摆动/支撑切换；
- 支撑腿的速度/力分配；
- 机身速度前馈。

### 14.3 整狗控制流水线

```text
IMU + 电机反馈
      │
      ▼
StateEstimator（姿态/角速度/机身速度/触地）
      │
      ▼
FSM（Idle/Stand/Trot/Fault）
      │
      ▼
GaitScheduler + FootholdPlanner
      │
      ▼
每条腿：SwingTrajectory / StanceController
      │
      ▼
LegController（joint_pos 或 foot_impedance）
      │
      ▼
Leg::toMotor → SafetyGuard → MotorBus（8 台）
```

### 14.4 机身控制

- 站立：高度/姿态 PD；
- trot：机身高度、roll/pitch、yaw rate；
- 足端力分配：简单 VMC/PD，不用一上来就 QP/MPC；
- IMU 装好后，`imu.enabled: true`，补 `StateEstimator`；
- 触地检测：足端力/电流/关节力矩，先做简单阈值。

### 14.5 整狗 bring-up 顺序

1. 8 台电机逐个 ID/方向/零点；
2. 每条腿单独 q=0 保持；
3. 四条腿同时悬空 q=0；
4. 整狗站立（低高度、低增益）；
5. 单腿摆动；
6. 对角小步 trot；
7. 加 IMU 姿态；
8. 加机身速度/转向；
9. 调参、加安全。

### 14.6 整狗前不要做的事

- 不要先写 `Fsm/BodyController/StateEstimator` 再回头补单腿；
- 不要在没有标定的情况下上整狗；
- 不要让 `--no-safety` 进入整狗；
- 不要把 `FakeBus` 的结果当成动力学验证；
- 不要在没有急停的情况下做整狗站立。

---

## 15. 常见坑

1. **q/dq 和 tau 的减速比方向不同**  
   q/dq 是 `sign*gear`，tau 是 `sign*gear`（关节侧）和 `sign/gear`（转子侧）。别把 tau 也写成乘 gear。

2. **`axis_sign` 和 `motor.sign` 混用**  
   前者是几何，后者是安装方向。

3. **`zero` 不是 q=0 的电机读数**  
   `zero` 是“模型零位对应的转子角”，标定后才有意义。

4. **单圈编码器**  
   上电第一次读数可能差一圈；`unwrap` 只能从第二次开始跟踪；必须 `setJointReference`/回零。

5. **`q_min/q_max` 不是实测限位**  
   现在是 CAD 估计 ±1.57，`limits_valid=false`。

6. **`FakeBus` 不是动力学**  
   q 直接等于命令，不能用来验证跟踪、接触、重力。

7. **固件 PD 和软件 PD 不能同时闭环**  
   当前 `jointPos` 只用固件 PD；`joint_kp/joint_kd` 没有参与。

8. **`kp_sdk/kd_sdk` 不是 N·m/rad**  
   是 0–25.599 的固件系数，SDK 发送乘 1280。

9. **`tau_ff_max_rotor` 是转子侧**  
   `JointCommand.tau_ff` 是关节侧，SafetyGuard 要先换算。

10. **`foot_y` 只用于整狗**  
    平面五连杆 FK/IK 不用它；左右腿符号不同。

11. **`--no-safety` 只用于台架**  
    它跳过标定门控和 SafetyGuard，实机不要用。

12. **日志只有 raw feedback**  
    摆动调试需要关节/足端/命令/安全码，后续要扩展。

13. **`Lf` 四条腿不完全一样**  
    不能拿 FL 的 Lf 套 FR/RL/RR。

14. **`robot_main` 还是空壳**  
    整狗入口没有实现，不要以为 `robot_main` 能跑。

---

## 附录 A：核心公式速查

```text
u(θ) = (cosθ, sinθ)
θ_i = α_i - s_i q_i
K_i = H + L1 u(θ_i)

C = circleIntersect(K0, L2, K1, L2, fk_branch)
ψ_i = atan2(C - K_i)
q_passive_i = s_i(β_i - ψ_i) - q_i
δ = γ - β_0
F = K0 + Lf u(ψ_0 + δ)

IK:
K0 = circleIntersect(H, L1, F, Lf, ik_branch[0])
φ = atan2(F - K0)
ψ0 = φ - δ
C = K0 + L2 u(ψ0)
K1 = circleIntersect(H, L1, C, L2, ik_branch[1])
q_i = s_i(α_i - atan2(K_i))

映射:
q_rotor = zero + sign * gear * q_joint
q_joint = sign * remainder(q_rotor - zero, 2π) / gear
tau_joint = sign * gear * tau_rotor
tau_rotor = sign * tau_joint / gear
```

## 附录 B：配置速查

```text
L1 = 0.135 m
L2 = 0.260 m
FL Lf = 0.27841 m
FR/RL Lf = 0.27855 m
RR Lf = 0.27841 m
gear = 6.33
stand_height = 0.2253 m
mass = 8.108 kg
loop_hz = 200
bench.swing.height = 0.045 m
bench.swing.duration = 2.8 s
q range = [-1.57, 1.57] rad（未实测）
zero_valid/limits_valid = false
```

## 附录 C：常用命令

```bash
# 构建
cmake -S . -B build
cmake --build build -j2

# 测试
ctest --test-dir build --output-on-failure

# 反馈
./build/bin/bench_main --feedback --fake --seconds 1

# 关节保持
./build/bin/bench_main --run --fake --seconds 1

# 摆动
./build/bin/bench_main --run --fake --swing --dx 0.06 --seconds 5

# 无硬件后端构建
cmake -S . -B build-nohw -DQUADRUPED_BUILD_HW=OFF
cmake --build build-nohw -j2
```

## 附录 D：名词

- **转子侧**：电机编码器/减速器前的量；
- **关节侧**：减速器后的量；
- **FK**：关节角 → 足端；
- **IK**：足端 → 关节角；
- **J**：关节速度 → 足端速度的雅可比；
- **FOC**：电机磁场定向控制，M8010 的正常模式；
- **固件 PD**：电机内部执行的位置/速度闭环；
- **软件 PD**：上位机算力矩；
- **标定**：确定 zero、方向、限位；
- **单圈展开**：把单圈编码器读数还原成连续多圈角；
- **trot**：对角小跑，FL+RR / FR+RL 交替。

---

## 最后

这套工程现在的核心不是“功能多”，而是把 **单腿的几何、映射、安全、日志、台架入口** 做成了可验证的最小闭环。

下一步最重要的不是继续加模块，而是：

1. 实机 `--calib` 采 zero 并回填；
2. 真总线反馈；
3. 实机 q=0 保持；
4. 小幅度慢摆；
5. 再谈整狗。

在标定和实机验证之前，任何“整狗”代码都只是纸上架构。
