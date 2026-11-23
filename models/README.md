# 模型

原始来源为本机 CAD 导出目录 `/home/w/桌面/jianmo`（21 个 STL）；2026-11-14 按真机整狗 `true-mjcf`（`/home/w/桌面/gow_dog/true-mjcf`，每件 STL 一个 mesh 的整狗 MJCF）重建了 `robot_fixed.xml` 的零点、质量和惯量。详细对比见工程根目录 `整狗模型对比与修改建议.md`。

- `robot_fixed.xml`：固定机身整狗仿真模型（16 关节：4 腿 × 2 大腿 + 2 小腿，无地面）。闭链由 4 个 `connect` 保持；含 4 个足端 site、`stand` 关键帧（全零 = 贴地站姿）、FL 两个位置执行器与两个力矩执行器。保留作运动学/标定参考。
- `robot_sim.xml`：最终仿真模型，四腿 8 个 torque actuator（`FL_M1_tau`…`RR_M2_tau`），base 有 `freejoint`，默认用 `equality/suspension_weld` 固定在 z=0.6 做浮空调试；地面在 z=0，足端用 site 处的 contact sphere，不拿 mesh 底做接触。落地调试时把 `suspension_weld` 的 `active` 置 0（运行时 `mjData.eq_active` 对应项置 0），base 自由下落。mesh geom 全部关闭碰撞，只保留 foot sphere 与 floor 的接触。当前执行器顺序为 FL/FR/RL/RR 各 rear(M1)/front(M2)。
  - **零点**：`q=0` = 真机 CAD 装配姿态（`true-mjcf` 的 `home`）——四足垫底面共面 `z=-0.223473`、髋轴离地 0.2253、大腿 3.105°/166.749°、小腿 −126.000°/−64.145°。旧零点（两大腿水平、`FL_zero` 关键帧）已废弃。
  - **质量/惯量**来自 `true-mjcf`：base 6.8 kg（`diag=(0.1631, 0.2663, 0.4172)`，机身系）、thigh 0.092、calf_rear 0.092、calf_front 0.051，整机 **8.108 kg**（原 jianmo 是 9.36 kg）。腿的 COM 位置与惯量主轴仍沿用 jianmo 网格，只把三主惯量按大小对到原轴序。
  - **足端 site**（`*_foot_contact_ref`）落在真机足垫中心（膝→垫心约 0.2784/0.2786）。注意：本模型 mesh 的足垫底面比真机低约 10 mm（jianmo 与真机 CAD 的零件差异），做接触仿真时不要直接拿 mesh 底面当脚底。
  - 关节 `range` 仍是 CAD 估计 ±1.57（`true-mjcf` 全部标 `cad_estimated`），实机限位未测。
- `robot.xml`：已删除（原 jianmo 浮动模型只作来源依据，运行时不使用）；`总览/` 里还留着历史副本。
- 大腿 body 的安装位置仍是 jianmo 的（髋 x=±0.23525，真机 ±0.23513/±0.23538，差 ~0.1 mm）；`config/robot.yaml` 用真机值。
- STL 及资源：由 XML 引用，保持完整（21 个，与 `true-mjcf` 的 579 个 mesh 不是同一批导出，哈希全不匹配）。
- `robot-semantics.json`、`package-check.json`：jianmo 导出时的元数据，其中 `robot-semantics.json` 仍按已删除的 `robot.xml` 记录、哈希已失效，只作历史参考。

足端参考点与两被动杆的闭链铰点不同；`stand` 关键帧只是模型姿态，不是电机上电绝对零点（电机 `zero` 仍需 `--calib` 标定）。几何已按真机 CAD 校正，质量/惯量仍是 CAD 估计，与实物一致性需实测。
