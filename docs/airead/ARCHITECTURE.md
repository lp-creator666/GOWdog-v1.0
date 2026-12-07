# 系统架构

覆盖 `no-air` 上基于 `d495216` 的当前工作区。一个 `quadruped` 可执行文件包含 7 个实现文件。程序用 `MotorBus` 切换设备后端，数值模块使用同一套腿状态和转子命令。[CMakeLists.txt](../../CMakeLists.txt#L16)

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
  上次反馈和当前墙钟 → 计划支撑、承重权重 → 支撑腿速度估计和摆动落点
  → 目标位置、速度和前馈力
  → footImpedance → Leg::toMotor → MotorBus::step → 后端 exchange
  → updateLegs → 读取一次最新 IMU → 查询同一时刻的关节观测
  → 独立读取基座真值 → 定时与日志
```

FL、FR、RL、RR 依次占用两个相邻槽，每腿先 rear 后 front。配置的 200 Hz 对应 5 ms 目标周期，步态与退出条件使用 `steady_clock`。nominal 足端来自第一次交换后的 FK。两后端共用编码器反馈推算的腿部速度。控制循环以计划支撑权重平均负的髋相对足端 x 速度，并在新摆动时将该估计传给落点函数。仿真 IMU 与基座真值只进入终端诊断。首帧直接交换绕过 `step` 温度门控，是已知缺陷。正常退出和常规异常路径通过 `BusGuard` 调用关闭总线，设备实际停机另需验证。[启动与主循环](../../src/main.cpp#L161) · [反馈与时间](../../src/main.cpp#L321)

`SimBus` 使用 `imu_site` 的局部安装旋转将传感器姿态、角速度和比力转换到机身坐标，比力仍对应传感器所在点。当前无延迟传感器在最后一个物理子步积分前采样。每次交换完成时保存一帧八路关节角和角速度，使用同一个 MuJoCo 时钟。`jointSampleAt` 用最近两帧对 IMU 时刻做线性插值，主循环以 `imu_sync_ok` 记录结果。步态继续使用最新电机反馈，`MotorFeedback::stamp_ns` 仍为主机时钟。基座速度真值由自由关节的航向和世界水平速度得到，可独立读取。[仿真后端](../../src/sim_bus.cpp) · [同步验证](TEST_REPORT.md#仿真-imu-与关节时间对齐)

## 标定路径

`runCalib` 使用官方 SDK，连续采样 200 次有效反馈，输出八台转子角均值与极差。调试人员按机械零姿态准备后运行，结果写到终端。当前代码在极差超标时同时输出失败状态与成功标志，使用该结果前应参阅已知问题。标定程序只采零偏，启动圈号、方向和实际行程另行核对。[标定](../../src/main.cpp#L351) · [已知问题](KNOWN_ISSUES.md)

运行参数和公式见 [ALGORITHM.md](ALGORITHM.md)，逐函数和文件阅读证据见 [工程认知报告](工程认知报告.md)。
