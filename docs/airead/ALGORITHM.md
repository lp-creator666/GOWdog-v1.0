# 算法与实现

本页参数对应 `no-air` 的平地步态调整工作区，父基线为 `ed0a8da`。参数以 `makeConfig()` 和运行的 MJCF 为准。[配置](../../src/config.cpp#L62) · [运行模型](../../models/robot/robot_sim.xml)

## 转子与关节

腿序 FL、FR、RL、RR，各腿分为 rear、front，对应槽号和电机 ID 0–7。每腿转子映射符号为 (+1,−1)，减速比 G=6.33。转子编码角先用 `remainder(当前−参考,2π)` 就近展开，首次参考来自 `setRef(0)`。转子一圈对应约 0.993 rad 关节角，首次测量需要可信的姿态参考。[布局](../../src/config.cpp#L79) · [展开与换算](../../src/kinematics.cpp#L129)

```text
q_joint   = sign · (q_rotor_unwrapped − zero) / G
dq_joint  = sign · dq_rotor / G
tau_joint = sign · G · tau_rotor
tau_rotor_command = sign · tau_joint_command / G
```

## 仿真 IMU 与关节时间对齐

设上一帧和当前帧的关节观测时刻为 `t0`、`t1`，IMU 采样时刻为 `t`。三者均使用 MuJoCo 物理时钟。若 `t0 ≤ t ≤ t1` 且 `t1 > t0`，用权重 `w = (t − t0) / (t1 − t0)` 分别插值八个主动关节的角度和角速度。插值在关节侧完成，直接使用仿真连续角度和 rad/s 角速度。

当前 1 ms 物理子步和 5 ms 控制周期下，从第二次交换开始可用最近两帧。典型时间是 `t0 = 5 ms`、`t = 9 ms`、`t1 = 10 ms`，因此 `w = 0.8`。帧不足、时间不在区间或结果非有限时，返回无有效观测。当前步态继续消费交换完成后的反馈。[插值实现](../../src/sim_bus.cpp#L301) · [误差验证](TEST_REPORT.md#仿真-imu-与关节时间对齐)

## 五连杆几何

- `Leg::fk` 用两大腿角 `αᵢ−axis_signᵢ·qᵢ` 和 L1=0.135 m 求两膝。两膝各作半径 L2=0.260 m 的圆，按 `fk_branch` 选交点 C。后膝向 C 的方向加上固定装配偏角 `γ−β[0]`，延伸 Lf 得足端。腿的 Eigen 二维向量 `(x(), y())` 对应髋局部物理 `(x,z)`。
- `Leg::ik` 用髋、目标足端的两圆求后膝，再恢复 C，以髋和 C 求前膝。两个交点按 `ik_branch` 选定。代码使用 `axis_sign` 处理几何角方向，前节的 `sign` 处理转子和关节方向。
- `Leg::jacobian` 对闭链两条定长约束求导，求出 C 的移动，再映射到足端，得到 `foot_vel=J·dq`。构成约束的两向量叉积绝对值不大于 10⁻⁹ 时返回失败，主循环的退化行为见已知问题。[FK 与 IK](../../src/kinematics.cpp#L38) · [雅可比](../../src/kinematics.cpp#L84) · [失效行为](KNOWN_ISSUES.md)

## 站立、相位与轨迹

| 生效参数 | 数值 |
|---|---|
| 质量、名义站高、控制目标 | 9.6 kg，0.2253 m，200 Hz |
| 站立、摆动、每段四脚重叠 | 1.0 s，0.09 s，0.17 s |
| 整周期、支撑时长、支撑占空比 d | 0.52 s，0.43 s，约 0.827 |
| 前向速度参考 | `v_ref=0.12 m/s`。实际迈步距离由落点和当前足端共同决定。 |
| 摆动抬高量 | 0.025 m |
| 支撑 Kp、Kd | (118,448.4)，(35,26) |
| 摆动 Kp、Kd | (354,531)，(11.8,17.7) |

`makeConfig()` 先由 `t_stance = t_swing + 2 × t_overlap` 得到单腿支撑时间，再以 `period = t_stance + t_swing` 和 `duty = t_stance / period` 派生整周期和占空比。[参数推导](../../src/config.cpp#L113)

- 站立每腿权重 0.25。小跑两组对角腿 FL/RR 和 FR/RL 相差半周期。单腿支撑期权重由首尾斜坡和中间平台 0.5 构成，摆动为 0。斜坡宽度 `d−0.5`。从换载中点进入小跑，四腿计划竖直前馈之和始终为 −mg。
- 摆动开始时从当前 FK 位置出发。落点 x 在名义足端上叠加 `(v/ω)tanh(ωT/2) + k(v−v_ref)`，其中 T 为支撑时长，`ω=√(9.81/stand_height)`，`k=0.5/(ω sinh(ωT))≈0.00891 s`。v 是计划支撑腿的 `−foot_vel.x()` 按承重权重归一化后的估计，仅使用雅可比有效且速度有限的样本。无可信样本时取 0。估计依赖支撑脚近似静止和基座转动较小的平地条件。z 保持名义高度。IK 同时筛选可解性和 0.05 rad 关节裕量。失败时将 x 偏移乘 0.7，最多检查 12 个候选，最后回退到名义足。
- 摆线以 `s=t/T_swing` 归一化相内时间，用 `s−sin(2πs)/(2π)` 插值两个坐标，并在 z 上加 `h(1−cos(2πs))/2`。速度由解析微分得到。该目标用于足端阻抗。
- 支撑切换时记录当前足端 x，并保留名义 z。小跑支撑的水平 Kp 设为 0，`v_des.x=−v_ref`，水平 Kd 乘 `2w`。竖直 Kp/Kd 不随 w 缩放，因此总足力会在重力前馈上叠加误差反馈。[参数](../../src/config.cpp#L107) · [落点](../../src/main.cpp#L106) · [相位](../../src/main.cpp#L223) · [支撑](../../src/main.cpp#L274) · [摆线](../../src/planner.cpp#L20)

## 足端阻抗与执行器

`F=Kp⊙(p_des−foot)+Kd⊙(v_des−foot_vel)+F_ff`，`tau_joint=JᵀF`，其中 `F_ff=(0,−mgw)`。dog 的固件 kp 与 kd 当前为 0。命令先由 `step` 在转子侧钳至 ±2.00 N·m，再由仿真映到关节侧，按 XML 的 gear=1 在执行器控制和力输出处限制为 ±4.0 N·m，等效转子约 ±0.632 N·m。模型另有 ±10 N·m 的铰链侧执行器合力矩限制。日志的峰值来自钳位前的转子请求，地面实际反力还取决于接触和动力学。[控制](../../src/controller.cpp#L23) · [软件钳位](../../include/bus.hpp#L65) · [仿真钳位](../../src/sim_bus.cpp#L244) · [执行器范围](../../models/robot/robot_sim.xml#L178)
