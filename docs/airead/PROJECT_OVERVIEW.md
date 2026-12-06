# GOWdog 工程总览

GOWdog 是一套四腿八电机的 C++17 控制工程。每腿为平面五连杆闭链，前后两个主动关节由 GO-M8010-6 驱动。系统用同一个控制程序对接 MuJoCo 仿真与 Unitree SDK。当前阶段验证平地站立和对角步态，开发状态以 [CURRENT_STATUS.md](CURRENT_STATUS.md) 为准。

## 快速接手

新协作者先读 [AI 工程协作规范](AGENTS.md)，再读当前状态、架构和决策。源码在 `src/`，公共头在 `include/`，运行模型及网格在 `models/robot/`，SDK 在 `third_party/unitree/`。

| 文档 | 回答的问题 |
|---|---|
| [CURRENT_STATUS.md](CURRENT_STATUS.md) | 当前分支实现了什么，验证到哪一步 |
| [ARCHITECTURE.md](ARCHITECTURE.md) | 程序如何启动，各模块怎样交换数据 |
| [DECISIONS.md](DECISIONS.md) | 为什么选择当前做法，什么证据会触发重新评估 |
| [REQUIREMENTS.md](REQUIREMENTS.md) | 产品目标、协作边界和待确定的验收条件 |
| [ALGORITHM.md](ALGORITHM.md) | 连杆、步态、落点、足端阻抗与力矩限幅怎么计算 |
| [KNOWN_ISSUES.md](KNOWN_ISSUES.md) | 当前缺陷、风险和各自的验证方法 |
| [CHANGELOG.md](CHANGELOG.md) | Git 基线及重要历史变化 |
| [TEST_REPORT.md](TEST_REPORT.md) | 可重跑命令、试验工况和结果 |
| [ROADMAP.md](ROADMAP.md) | 开发优先级和进入下一阶段的依据 |

## 构建与运行入口

从仓库根目录构建和启动。CMake 构建使用 C++17、Eigen3、Threads，仿真运行需要 MuJoCo，窗口另需 GLFW/OpenGL。按本机安装位置替换 MuJoCo 路径。

```bash
cmake -S . -B build-sim -DCMAKE_BUILD_TYPE=Release -DMUJOCO_PATH=/path/to/mujoco
cmake --build build-sim -j2
./build-sim/bin/quadruped dog --sim --seconds 1
```

CMake 找不到 MuJoCo 时仍可能成功生成仅含实机后端的程序。配置输出和 `dog --sim` 的实际结果可以确认后端是否包含。仿真的模型路径相对于工作目录。入口 `calib` 用于采集实机零偏，`dog --real` 用于实机控制，按实机授权和当前状态使用。[构建配置](../../CMakeLists.txt#L51) · [入口校验](../../src/main.cpp#L45)

## 历史资料

- [工程认知报告](工程认知报告.md)、[独立技术审查报告](独立技术审查报告.md)及[工程交叉验证与开发路线](工程交叉验证与开发路线.md)保留 2026-12-06 阶段的详细证据。知识库中的当前状态链接到这些记录，便于以后追溯。
- [旧工程框架](../工程框架.md)和[旧 SDK 说明](../unitree_sdk_说明.md)包含早期接口、参数或工具盘点，按历史资料阅读。旧运动学说明可用 `git show ed0a8da:docs/kinematics_cpp.md` 查阅。当前行为以文件基线相符的源码和实测记录为准。
