# FIC1 离线实机适配交接进度

- 当前状态：已完成
- 当前阶段：全部离线验收通过，文档、媒体与进程检查完成
- 最后更新：2026-11-21（America/Edmonton）
- 工作空间：`/home/zichen24/Workspace/fr3_ws`
- 基线：`main` / `7fd07b0`
- 任务分支：`codex/fic1-offline-hardware-adaptation`
- 本次授权：2026-11-21 恢复完整离线实现与验证；设备连接另行授权。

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

- 主实验：[fic1_validation.json](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_20deg/gazebo/fic1_validation.json)。
- 半步长：[fic1_validation.json](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_20deg/gazebo_half_step/fic1_validation.json)。
- 原模型核对：181 个状态点，最大绝对差 4.62e-13；见 [fic1_model_check.txt](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_20deg/reference/fic1_model_check.txt)。
- 原来源与图表入口：[来源清单](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_20deg/fic1_provenance.json)、[中文结果说明](../../reports/zh-cn/fic1-fr3-20deg.md)。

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

## 2026-11-21 恢复实施

- 工作区起始干净，沿用 codex/fic1-offline-hardware-adaptation；HEAD 为 5235324。
- 已阅读 FIC1/FIC2、现有控制/接触/launch 与官方后端源码；已读取新版小写 docs/fic1-simscape.md 作为文档结构依据。
- 发现官方模型语义组件的刷新函数是 private，缓存按墙钟更新。按 PLAN 新增的冻结设计，使用项目内最小语义快照适配器，避免修改上游。
- 下一步：完成数值核对及插件构建，再开始七轴 Gazebo 运行。

- 用户修订：直接使用 hmfc 已有 FR3 −20° ODE CSV，不生成新 ODE。已移除本次新建的 ODE 生成脚本和输出；未修改 hmfc。首 1 s 平滑启动的差异单列，已有 ODE 的稳态跟踪比较窗口预设为 8 s 后。
- franka_bringup 整包的运行依赖包含移动平台等未安装包；直接组合已安装 franka_hardware 官方 Xacro 宏，保持单 FR3 的最小构建范围。

### 阶段一、二核对

- fr3_hmfc 编译通过；新增控制器库与 Gazebo 目标分离。
- fic1_seven_check 通过：原二维退化误差 2.13e-14，参考路径组合映射最小奇异值 0.101；50 个全七轴扰动状态的 Jdot 方向差分最大差 5.03e-13。
- 同一实际控制器实例通过 7 个命令 / 24 个状态接口、激活、1200 个显式快照周期、命令顺序与模型输出一致性、重复时间拒绝及故障零命令释放检查。
- trial_01 为未安装新 launch 的启动失败；trial_02 为 franka_bringup 整包缺失；trial_03 已激活，正在七轴动态验证。后续采用已安装官方硬件宏的小型项目 Xacro。
- ODE 对照直接读取 ../hmfc/results/fic1_nac1_iac1_fr3_20deg/fic1/wam_move_kf_0.csv；X/Z 映射为 (0.45+x_t,0.2)，关节力矩映射为 (-tau1,tau2)。启动窗口、2 s 后力和 8 s 后跟踪分别报告。

### 最终版阶段性证据

- 七轴 final 主实验完整 36 s、36,001 行通过；直接读取 hmfc 既有 ODE。8 s 后位置最大差 0.0111 mm、速度最大差 0.00420 mm/s；2 s 后力最大差 0.00121 N。首 1 s 平滑启动导致全程最大位置差 28.3 mm，原 ODE 的即时加载与平滑加载分别报告。
- 姿态保持最大偏差 0.00349 rad（关节 6），组合映射最小奇异值 0.101，限幅样本 0，模型/关节差 0。实际计算中位耗时 236 μs、最大 571 μs（主实验当前记录）。
- 原始 trial_03 的 +10 N 接触产生约 −10 N 的官方估计；项目仿真适配器仅统一 O/K 外力与 TCP 标量的符号，保持官方 tau_ext_hat_filtered 原语义。final 的最终估计为 +10.0 N。
- 最终模型/状态 ABI 夹具改为 pluginlib 加载同一个共享库，生命周期/再激活、重复时间、陈旧状态、腕部越限及输出一致性检查通过。预期错误日志属于故障注入。
- offline_contract.json 通过：真实官方宏、七轴 effort、六个 TCP 标量、相同控制器类型/库、库直接依赖无 Gazebo；无设备连接。
- 旧数据后处理回归通过，原 181 个模型核对仍为最大差 4.62e-13。旧源数据及 hmfc 保持原样。
- LaTeX 图表与 121 帧七轴 GIF 已生成，已视觉检查七轴力矩和场景；双语说明已建立，结果表及 README 待最终核对后补齐。
- 下一步：等最终 no_contact 结束后运行 fic1_seven_verify.py、补齐结果表、检查链接和进程、审查 git diff 并提交。最终结果目录为 final、half_step_final、no_contact；其他 trial/gazebo/half_step 是诊断或已中断运行。

## 最终验收与交接（2026-11-21）

- `final` 与 `half_step_final` 均完成 36 s / 36,001 行，`fic1_seven_verify.py` 全部通过。8 s 后位置差分别为 0.0111 / 0.0111 mm，速度差为 0.00420 / 0.00422 mm/s；2 s 后力差均为 0.00121 N。
- 两种物理步长全程最大位置差 9.22 μm，8 s 后最大差 0.132 μm。原 ODE SHA-256 保存在主/半步长报告与 provenance.json；直接使用 hmfc 已有数据。
- 无接触运行完成 36 s，最大保持偏差 7.14e-7 rad、2 s 后最大法向位置差 1.43 μm，施加力为零，状态一致性和限幅检查通过；这一步同时核对物理时间与接触开关解耦、后端重力补偿一次。
- 无接触数据完整写出后，串行实验的执行会话退出码为 143，运行器清理未完成。按该实验独立 GZ_PARTITION 清理了四个所属进程，process_audit.json 的 remaining 为空。主实验及半步长运行器正常结束。
- 新增完整中英说明 docs/fic1-offline-hardware.md 与 docs/zh-cn/fic1-offline-hardware.md；同步 README 与 INTERFACES 双语文件，修正真实后端 TCP 标量导出说明和 README 的两个旧部署链接。
- 图表包含位置、速度、接触力/估计、控制输入、七轴力矩/速度/位置、保持误差及 ODE 差异；LaTeX/IEEE 栏宽，PNG/PDF；场景截图与 121 帧七轴状态回放 GIF 保存在 docs/figures/fic1_fr3_offline_hardware。已视觉检查七轴力矩、位置、接触力与场景。
- 诊断 trial_03、half_step、gazebo 的 CSV 压缩归档；最终三套完整 CSV 原样保留。trial_01/02 是启动诊断；bringup_build.txt 记录未安装移动平台依赖导致整包构建未执行，随后采用官方硬件宏组合完成本项目构建。
- 最终构建、共享库 pluginlib 夹具、真实配置静态检查、主/半步长/无接触、旧模型与旧数据回归、来源哈希及文档链接检查齐全。最终库直接依赖与来源版本见 offline_contract.json。
- 当前开发分支保持 codex/fic1-offline-hardware-adaptation；本任务提交前审查差异，合并 main 和推送待用户分别授权。

## 后续设备阶段

1. 按新双语说明标定 TCP/负载与基系表面，填写 robot_ip，完成真实设备实验的独立授权。
2. 在物理 FR3 上验证 FCI 通信、控制时序、传感符号与滤波以及接触启动过程。
3. IAC1/NAC1 移植继续采用同一控制/后端分工，另立任务。

- 启动瞬态补充：主/半步长首 1 s 原始接触力峰值为 21.0 / 20.7 N，最大离面间隙 0.459 / 0.453 mm；结果表保留这些物理步极值。2 s 后进入上述正接触评价窗口。

- 最终媒体复核发现一次重绘任务被中断，已将 GIF 改为临时文件完成后原子替换，并将动态时间标签采用 LaTeX 数学语法的即时渲染。重新生成成功，121 帧全部解码通过；最终静态图与 GIF 一致。253 个文档本地链接及围栏检查通过，git diff --check 通过。
