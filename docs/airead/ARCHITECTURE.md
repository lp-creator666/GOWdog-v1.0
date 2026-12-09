# 系统架构

覆盖 `no-air` 上基于 `6f4074b` 的当前工作区。程序用 `MotorBus` 切换设备后端，数值模块使用同一套腿状态和转子命令。启用 OSQP 后可使用仿真 MPC 站立、小跑并行观测和小跑闭环。[构建配置](../../CMakeLists.txt)

## 模块关系

| 模块 | 主要接口与职责 |
|---|---|
| 类型与配置 | `types.hpp` 定义转子、关节及腿的数据结构。来自 `makeConfig()` 的配置固定四腿、八电机、端口、零偏、步态及保护阈值。[类型](../../include/types.hpp) · [配置](../../src/config.cpp#L62) |
| 入口与整狗调度 | `main` 解析参数并调用 `runDog` 或 `runCalib`。`runDog` 管理阶段时间、腿相位、承重权重、落点、反馈更新和日志。每个 `LegRig` 持有一条腿及跨拍的目标与摆动状态。[入口](../../src/main.cpp) · [LegRig](../../src/main.cpp#L90) |
| 腿运动学与转换 | `Leg::update` 把两台电机反馈变为关节角、足端及雅可比，`Leg::toMotor` 将关节命令换回转子侧。[运动学](../../src/kinematics.cpp#L141) |
| 规划与控制 | `SwingTrajectory` 从起点、终点、抬高量和持续时间生成一个摆动的足端位姿参考及速度。`LegController::footImpedance` 根据参考与腿状态算两关节前馈力矩。[规划器](../../src/planner.cpp#L8) · [控制器](../../src/controller.cpp#L23) |
| 后端接口 | `MotorBus::step` 做命令限幅、实际交换和反馈校验。`baseState` 提供仿真基座真值，`jointSampleAt` 按给定时刻查询关节角和角速度。当前这两个观测接口均由 MuJoCo 实现。[总线](../../include/bus.hpp) |
| IMU 观测接口 | `ImuSource::latest` 读取已有样本，失败时清空输出并返回 false。`ImuSample` 使用机身 FLU（前、左、上）、机身到世界的 WXYZ 四元数、rad/s 角速度、m/s² 比力和数据源采样时间。当前唯一来源是 MuJoCo。[接口](../../include/imu.hpp) |
| Unitree 实机 | 四个串口，按电机数组顺序逐台调用 SDK 的 `sendRecv`。配置为每腿一口两台，四条通道在当前实现中顺序工作。校验 ID、模式和 SDK 反馈标记，遇第一个无效反馈结束本轮。[实机后端](../../src/unitree_bus.cpp#L55) |
| MuJoCo 仿真 | 绑定八个 torque actuator、活动关节和名为 `root` 的自由关节，并尝试绑定 IMU。每次交换推进五个 1 ms 子步。三维自由基座与足底接触由 MJCF 描述，运行模型用完整 CAD 网格渲染，脚球负责碰撞。窗口可选，绘制在同一交换路径中。[仿真后端](../../src/sim_bus.cpp) · [模型](../../models/robot/robot_sim.xml) |

## dog 启动和运行

```text
main → parseArgs → makeConfig → runDog → 选择并打开后端
  → 创建四个 LegRig → 零命令 exchange → setRef(0) → 首帧 FK 和 q 限位
每拍
  上次反馈和运行时间 → 计划支撑、承重权重 → 支撑腿速度估计和摆动落点
  → 目标位置、速度和前馈力
  → footImpedance → Leg::toMotor → MotorBus::step → 后端 exchange
  → updateLegs → 读取一次最新 IMU → 查询同一时刻的关节观测
  → 独立读取基座真值 → 定时与日志
```

FL、FR、RL、RR 依次占用两个相邻槽，每腿先 rear 后 front。配置的 200 Hz 对应 5 ms 目标周期。`steady_clock` 用于墙钟调度和实机运行时间，仿真的步态相位及退出条件以交换后的 MuJoCo 时间为准。`--view` 的绘制间隔至少 33 ms，仿真结束日志给出两种耗时和世界坐标净位移。nominal 足端来自第一次交换后的 FK。两后端共用编码器反馈推算的腿部速度。控制循环以计划支撑权重平均负的髋相对足端 x 速度，并在新摆动时将该估计传给落点函数。默认步态中的仿真 IMU 与基座真值用于终端诊断。首帧直接交换绕过 `step` 温度门控，是已知缺陷。正常退出和常规异常路径通过 `BusGuard` 调用关闭总线，设备实际停机另需验证。[启动与主循环](../../src/main.cpp) · [仿真后端](../../src/sim_bus.cpp)

`SimBus` 使用 `imu_site` 的局部安装旋转将传感器姿态、角速度和比力转换到机身坐标，比力仍对应传感器所在点。当前无延迟传感器在最后一个物理子步积分前采样。每次交换完成时保存一帧八路关节角和角速度，使用同一个 MuJoCo 时钟。`jointSampleAt` 用最近两帧对 IMU 时刻做线性插值，主循环以 `imu_sync_ok` 记录结果。步态继续使用最新电机反馈，`MotorFeedback::stamp_ns` 仍为主机时钟。基座速度真值由自由关节的航向和世界水平速度得到，可独立读取。[仿真后端](../../src/sim_bus.cpp) · [同步验证](TEST_REPORT.md#仿真-imu-与关节时间对齐)

## 仿真状态估计影子模式

`--state-shadow` 在启动时通过 `SimBus::configureStateShadow` 读取 MJCF 的零位质量、关节和刚体质心力臂。在每个交换完成后的同步 IMU 采样时刻，根据已知步态相位和八个主动关节估计基座状态、整机质心和承重脚。估计器只消费同步 IMU、关节观测、步态计划和静态模型参数。仿真后端另记录同一物理子步的基座、整机质心和法向力真值，`StateShadowComparison` 用它统计误差。已有 MPC 仍使用其同步真值观测，影子估计结果进入诊断日志。[估计器](../../src/state_estimator.cpp) · [后端](../../src/sim_bus.cpp) · [主循环](../../src/main.cpp)

## MuJoCo MPC 原地站立

`dog --sim --mpc-stand` 从 MuJoCo 物理步结束后的状态生成同步真值。仿真后端使用独立 `mjData` 重算接触、根刚体子树质心及速度，以同一时间戳提供姿态、足地接触点和法向力。站立 MPC 求得第一步支撑力后，主循环沿用 `Leg::toMotor` 下发关节力矩。原地站立约 1 s 后接管，支撑异常时回到局部足端阻抗。[真值接口](../../src/sim_bus.cpp) · [站立控制器](../../src/mpc_stand.cpp)

## MuJoCo 小跑 MPC 并行观测

`dog --sim --mpc-trot-shadow` 在每个小跑控制拍采集仿真同步真值，每四拍提交一次该观测和落足预览。`TrotShadow::sample` 以 20 ms 步长求解十步支撑力 QP。首步只启用计划支撑且法向力超过 5 N 的脚。后续按当前步态相位预测支撑，当前仍在摆动的脚沿用已锁定 Raibert 目标，其余脚用当前估速预览下次目标。在预测着地步，落点按当前机身姿态、参考前向速度和水平地面投影，力矩映射使用落足构型的雅可比。首步横滚力矩是软目标，预测状态仍为纵向模型。[主循环](../../src/main.cpp) · [小跑预测](../../src/mpc_trot.cpp)

QP 每步限制摆动脚足力为零、受载脚在摩擦约束内、足力对应的关节力矩在 ±4.0 N·m 内。主线程把同期的观测和落足预览复制给 `TrotShadowWorker`，继续用局部 VMC 命令推进物理。后台线程组装和求解 QP，仅保留一个待处理快照。新样本替换尚未求解的旧快照时，日志 `dropped` 加一。正常退出时等待最后在途和待处理样本完成。[后台求解](../../src/mpc_trot.cpp) · [QP 约束](../../src/mpc.cpp) · [验证结果](TEST_REPORT.md#小跑-mpc-并行验证)

## MuJoCo 小跑 MPC 闭环

`--mpc-trot-shadow` 与 `--mpc-trot` 共用后台求解和每 5 ms 更新的 `TrotHandoff`。后台返回首步世界系足力、源时间戳和支撑掩码。主线程读取同一物理时刻的承重和姿态，以当前雅可比重算关节力矩。接管条件包括至少两条计划支撑脚实际承重、掩码与解一致、解来自最近一次掩码变更之后、解龄不超过 25 ms、力矩满足 ±4.0 N·m。闭环模式对承重腿用四个有效拍从 VMC 渐入 MPC，其他腿沿用原命令。任一接管条件失效时该拍全体回退到 VMC。影子模式记录同一判定结果并继续使用 VMC 命令。[接管实现](../../src/mpc_trot.cpp) · [命令路径](../../src/main.cpp)

### 仿真小跑的估计运动输入

`--mpc-trot --estimated-state` 复用 `StateEstimator`。主线程把上一交换中同步的姿态和质心速度推进到当前控制时刻。默认时间差为 1 ms，最大允许估计解龄为 5 ms。角速度直接由 IMU 换到世界系，姿态用该角速度推进，质心速度用 IMU 推算的基座加速度短时推进。当前承重点、质心位置和承重掩码由同步 MuJoCo 真值提供。求解和关节力矩映射使用同一估计姿态。估计失效、超龄或时间戳异常时当拍回退 VMC。影子比较继续统计估计和真值之差。[输入适配](../../src/main.cpp) · [测试记录](TEST_REPORT.md#小跑-mpc-估计姿态与速度闭环)

可在上述模式加 `--estimated-height`。将估计的质心高度短时推进到同一控制拍后，用于 MPC 当前状态。首次进入预测的观测同时锁定高度参考，该参考也用于预测接触力臂。估计样本时刻距最后一次双足及以上的高度校正超过 25 ms 时，高度判为失效并触发 VMC 回退。水平位置、足地接触位置和实际承重继续由 MuJoCo 提供。[高度观测](../../src/state_estimator.cpp) · [参考与力臂](../../src/mpc_trot.cpp) · [对照验证](TEST_REPORT.md#小跑竖直估计与高度闭环)

## 标定路径

`runCalib` 使用官方 SDK，连续采样 200 次有效反馈，输出八台转子角均值与极差。调试人员按机械零姿态准备后运行，结果写到终端。当前代码在极差超标时同时输出失败状态与成功标志，使用该结果前应参阅已知问题。标定程序只采零偏，启动圈号、方向和实际行程另行核对。[标定](../../src/main.cpp#L351) · [已知问题](KNOWN_ISSUES.md)

运行参数和公式见 [ALGORITHM.md](ALGORITHM.md)，逐函数和文件阅读证据见 [工程认知报告](工程认知报告.md)。
