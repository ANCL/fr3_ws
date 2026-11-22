# FIC1 离线实机适配交接进度

- 当前状态：待执行
- 当前阶段：计划已整理，控制器适配尚未开始
- 最后更新：2026-11-21（America/Edmonton）
- 工作空间：`/home/zichen24/Workspace/fr3_ws`
- 基线：`main` / `7fd07b0`
- 任务分支：`codex/fic1-offline-hardware-adaptation`
- 本次授权：编写并提交新的交接计划；实现工作待后续执行指令，设备连接另行授权。

## 用户目标与已确认决策

- 目标是一个 FIC1 控制器插件，先在 Gazebo 验证，再通过切换后端和实际标定配置用于真实 FR3。
- 离线阶段完成代码、构建、接口核对、七轴 Gazebo 实验及文档；当前只交接该计划。
- 当前场景为关节 2/4 力矩驱动、关节 1/3/5/7 固定零位、关节 6 固定在 pi/2。五个锁轴是 URDF fixed 机械约束。
- 现有 Gazebo 采用单侧柔顺点平面接触，MATLAB ODE 采用刚性约束。保留这一理想锁轴基准，新增由完整七轴控制实现姿态保持的工况。
- 以 FIC1 为范围，继续使用真实法向和 kf=0。−20°是 MATLAB 对比工况标识；本任务未展开 IAC1/NAC1 实现。

## 本次已完成的核对

- `git status --short` 在开始时为空，当前 main 已包含此前合并结果及后续 README 更新；新分支从 `7fd07b0` 创建。
- 已阅读全局/项目 AGENTS.md、task-handoff、ponytail、原任务两份交接文件及当前控制器、模型、接触系统、硬件桥接、CMake 和保存的验收 JSON。
- 已复核当前真实后端的七轴接口数量检查、`fr3/robot_time`、语义模型/状态和按 URDF 传感器声明导出的 TCP 标量。
- 已复核官方 Franka Gazebo 装饰器的模型/状态导出及后端重力叠加，真实 libfranka Torques 的去重力/摩擦指令约定。
- 已复核语义模型的显式刷新及缓存路径，普通 fake hardware 与完整语义接口的覆盖差异纳入计划。
- 本次只新增本目录的 PLAN.md 和 PROGRESS.md；旧任务记录和控制器源码保持原样。
- 交接文档检查通过：18 个本地链接、Markdown 代码围栏及表述检查；本次未运行构建、控制器测试或仿真。

## 可复用的原验收证据

以下数值来自已保存报告，本次未重跑仿真。

| 证据 | 主实验 | 半步长实验 |
| --- | ---: | ---: |
| 物理步长（微秒） | 100 | 50 |
| 轨迹时长（s） | 36 | 36 |
| 对 ODE 最大位置差（mm） | 0.0574 | 0.0558 |
| 对 ODE 最大速度差（mm/s） | 0.672 | 0.491 |
| 50 ms 后最大力差（N） | 0.0593 | 0.0292 |

- 主实验：[fic1_validation.json](../../../results/fic1_fr3_20deg/gazebo/fic1_validation.json)。
- 半步长：[fic1_validation.json](../../../results/fic1_fr3_20deg/gazebo_half_step/fic1_validation.json)。
- 原模型核对：181 个状态点，最大绝对差 4.62e-13；见 [fic1_model_check.txt](../../../results/fic1_fr3_20deg/reference/fic1_model_check.txt)。
- 原来源与图表入口：[来源清单](../../../results/fic1_fr3_20deg/fic1_provenance.json)、[中文结果说明](../../zh-cn/fic1-fr3-20deg.md)。

## 关键文件与具体差距

| 文件 | 当前实现与后续工作 |
| --- | --- |
| [fic1_controller.cpp](../../../src/fr3_hmfc/src/fic1_controller.cpp) | 只声明两轴 effort，依赖 fic1_clock/time，update 写入和刷新文件；需统一七轴、时间及非实时记录 |
| [fic1_model.hpp](../../../src/fr3_hmfc/include/fr3_hmfc/fic1_model.hpp) | 用常量填充另外五轴，使用两轴 M/J 和解析平面 Jdot*dq；当前输出含重力总力矩，限值写死为 87 |
| [fic1.launch.py](../../../src/fr3_hmfc/launch/fic1.launch.py) | 将五轴改为 fixed，移除关节摩擦和碰撞几何；原入口保留，新工况另行生成七轴模型 |
| [fic1_hardware.cpp](../../../src/fr3_hmfc/src/fic1_hardware.cpp) | 包装通用 GazeboSimSystem，导出仿真专属时间；与官方七轴模型/重力后端契约统一 |
| [fic1_contact.cpp](../../../src/fr3_hmfc/src/fic1_contact.cpp) | 点运动学和受力连杆按平面 q2/q4 写死；新增完整七轴/TCP 运动学，继续使用物理步关节状态 |
| [FrankaRobotModel](../../../src/franka_ros2/franka_semantic_components/src/franka_robot_model.cpp) | 可复用 M/c/g/J/pose 与 refreshRobotState；需核对取样、缓存及计算耗时 |
| [真实硬件接口](../../../src/franka_ros2/franka_hardware/src/franka_hardware_interface.cpp) | 提供七轴、robot_time 和语义接口，要求整组七轴 effort，网络连接放在后续设备阶段 |
| [官方 Gazebo 后端](../../../src/franka_ros2/franka_gazebo/franka_gazebo_hardware/src/franka_gazebo_hardware_interface.cpp) | 提供七轴模型/状态并添加重力；当前未导出与真实后端同名的 robot_time，需要项目适配 |
| [fic1_collect_evidence.py](../../../scripts/fic1_collect_evidence.py) | 会重写旧报告和来源清单；新任务先复用检查思路并输出到独立目录，保留旧数据 |

## 已知问题与决策

- 七轴任务映射、姿态保持与接触力耦合推导仍待执行，阶段一先完成数学设计。保持原二维任务，并检查组合任务维数及非奇异区域。
- 之前的接口说明中，TCP 标量的硬件可用性描述与当前真实后端源码存在差异；后续以实际源码、URDF 和接口枚举为依据，必要时同步修订双语说明。
- 旧运行曾出现异步 ROS 时间重复、低速连杆位姿/速度组件缓存导致接触力尖峰。新后端继续以物理步时间和完整关节状态为依据，时间提供与接触开关解耦。
- 普通 GenericSystem 用于其已导出的接口检查；模型/状态语义组件通过官方测试夹具或最小测试夹具验证。离线测试记录各自覆盖范围。
- 后续新工况的姿态保持容差、平滑时序、变化率和限幅阈值仍待阶段一冻结；运行结果与同配置数值参考比较。

## 下一步可直接执行

1. 收到执行/恢复指令后，先读取本目录两份文件，确认当前分支、工作区和官方依赖版本；已有分支直接延续。
2. 阅读 TCST26-1104 的 FIC1/FIC2，检查完整七轴动力学，完成 PLAN.md 阶段一的方程、姿态保持设计和验收配置。
3. 在本目录记录设计结论与数值检查证据，再实施统一接口和控制器；数据使用新目录，如 `results/fic1_fr3_offline_hardware/`。
4. 全阶段离线执行；真实配置只静态生成和检查，设备连接待用户明确授权。

## 恢复指令

“按 `docs/handoff/1121-2-fic1-offline-hardware/PLAN.md` 和 `PROGRESS.md` 接着执行离线实机适配；保留现有理想锁轴基准，全程不连接实际机械臂。”
