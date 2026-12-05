# 模型

原始来源为本机 CAD 导出目录 `/home/w/桌面/jianmo`（21 个 STL）；2026-11-14 按真机整狗 `true-mjcf` 重建了零点、质量和惯量。

## 两个 XML

- `robot_sim.xml`：**唯一运行时模型**。四腿、16 关节、8 个 torque actuator（`FL_M1_tau`…`RR_M2_tau`，M1=rear，M2=front），base 有 `freejoint`，地面在 z=0，足端为 contact sphere，mesh 全部关闭碰撞。
  - base 为自由关节；运行时把 `qpos[2]` 设为 0.2453 m，自由落地。
  - 默认 keyframe `stand`：base z=0.2453，16 关节 q=0；`q=0` 是真机 CAD 装配姿态。
  - 质量 9.6 kg；base 8.292 kg；大腿/小腿参数来自 `true-mjcf`；新增 1.492 kg 暂按 base 质心、等比放大 base 惯量（×1.219）；实际电池/工控机/IMU 的质心偏移尚未回填。
  - 足端 site `*_foot_contact_ref` 在真机足垫中心；模型 mesh 足垫底面比真机低约 10 mm，接触不要拿 mesh 底面。
  - 关节 `range` 仍是 CAD 估计 ±1.57，实机限位未测。
- `robot_fixed.xml`：只作 q=0 运动学/标定参考，**不参与运行**。base 固定，只有 FL 的 4 个 actuator，无地面；不能给 `SimBus` 用。

## 配置与标定

- `src/config.cpp` 使用真机几何值（髋 x、脚 y 等），`robot_fixed.xml` 里大腿 body 的 jianmo 安装位置 `0.23525` 只是网格位置，不是配置零点。
- `q=0` 是 CAD 装配姿态，不是电机上电绝对零点；M8010 单圈编码器断电后有 `2π/6.33≈56.9°` 关节角歧义，必须用 `quadruped calib` 采 `zero`。
- `calib` 只打印 8 台 zero，不自动改配置；回填后把 `robot.calibrated` 改成 true，实机 `dog` 才允许运行。
- `dog` 的力矩上限是 `safety.tau_dog_max_rotor`。

## 其他

- `robot.xml` 已删除；`总览/` 里是历史副本。
- STL 及资源由 XML 引用，保持完整；`.json` 是 jianmo 导出元数据，仅作历史参考。
- 质量/惯量仍是 CAD 估计，和实物一致性需实测。
