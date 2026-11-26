# Contact-control-franka 仿真与实机适配计划

## 目标和首个工况

将 `contact-control-franka` 作为面向 Gazebo 与实体 FR3 的控制软件仓库，在其中维护同一份控制器源码和两个运行适配器。用 Gazebo 的 exp020 场景验证后，将通过验收的控制器提交与参数用于实体 FR3。保留现有 CMake 实机构建和 `fr3_ws` 的 colcon 仿真入口。

首个迁移对象是实机 `cartesian_iac1_tracking_control` 中的 IAC1E2 跟踪分支。它采用关节 2、4 的平面降阶控制，其余五轴用关节 PD 保持。现有 exp020 预载静止调节采用七轴逆动力学与独立姿态目标，保留作为场景和后端的回归基线。新的 exp020 入口使用实机跟踪分支，从接触前间隙启动，先做零位移，再验证短程跟踪。 [实机控制器](../../../src/contact-control-franka/src/cartesian_force_program.cpp) · [现有 exp020 调节实现](../../../src/fr3_hmfc/src/cartesian-iac1e2-exp020-regulation-controller.cpp) · [exp020 场景](../../reports/zh-cn/iac1-tracking-exp020-model.md)

## 代码和构建边界

```mermaid
flowchart LR
  subgraph K[contact-control-franka]
    S[ros2_control 适配器] <--> C[IAC1E2 核心]
    C <--> F[FCI 适配器]
  end
  G[fr3_ws 中的 Gazebo exp020 场景] <--> S
  F <--> R[实体 FR3]
```

| 位置 | 计划职责 |
| --- | --- |
| `contact-control-franka/control/` | 新增独立 CMake 库，集中放置共享参数校验、周期计算、任务参考、寻面与接触状态、适应律、力矩限幅和退出原因。库使用固定尺寸类型，控制步骤不读写文件。 |
| `contact-control-franka` 实机程序 | 保留现有命令、试验配置、预热与操作确认、空载采样和 FCI 连接。用 `robot.control()` 的状态与周期驱动共享库，并保留驱动层的速率限制和 `MotionFinished` 退出路径。 |
| `contact-control-franka/adapters/ros2_control/` | 新增 IAC1E2 仿真控制器插件源码。沿用 `FrankaSnapshot` 使用的状态与模型接口，负责生命周期、状态映射、七轴 effort 写入和日志。 |
| `fr3_ws/src/fr3_hmfc/` | 提供 exp020 场景、Gazebo 硬件和接触后端、启动配置与 ros2_control 插件注册。引用实机子模块里的控制器源码。 |

实机顶层 CMake 和 `fr3_hmfc` 均引用 `control/` 中同一个 CMake 目标。首版由 `fr3_hmfc` 用 `add_subdirectory` 引入共享核心，静态库开启位置无关代码。`fr3_hmfc` 编译子模块提供的 ros2_control 插件源码，并完成插件安装和注册。实机顶层 CMake 继续使用现有 FCI 构建入口，ROS 2 依赖由仿真构建提供。开始仿真接入后，工作区构建前需初始化已固定版本的实机子模块。 [现有独立构建检查](../../../scripts/check_contact_control_franka_build.sh) · [ROS 2 Jazzy 控制器接口](https://control.ros.org/jazzy/doc/ros2_controllers/doc/writing_new_controller.html) · [libfranka 0.18.2 FCI 接口](https://frankarobotics.github.io/libfranka/0.18.2/classfranka_1_1Robot.html)

## 周期接口契约

建议采用小接口 `reset` 和 `step`。后端在每周期给出同一时刻的状态、模型访问和采样间隔。核心返回七轴力矩、阶段、退出原因及诊断值，调用方应用命令并记录，故障后的停止动作由各后端处理。

| 信号 | 统一规则和核查方式 |
| --- | --- |
| 状态与时间 | 按 FR3 关节 1–7 传入 `q`、`dq`、基座系软件 EE 位姿、上一周期命令与 `dt`。FCI 使用回调周期，首帧允许 `dt=0`。Gazebo 使用当前仿真硬件导出的 `fr3/robot_time`，检查重复、回退和超期样本。重启或重新激活时重置控制状态。 |
| 模型 | 让同一个控制步访问采样姿态以及 `q±ε·dq_active` 处的雅可比和质量矩阵，保留 IAC1E2 的方向差分和降阶 Coriolis 计算。两端用相同的软件 EE、`F_T_EE`、载荷参数约定。球心用于接触几何，控制计算沿用软件 EE，力矩换参考点时显式变换。 |
| 外力 | 基座系下环境作用在机械臂上的力为统一输入。实机代码对 FCI `O_F_ext_hat_K` 取反后扣除空载基线。现有 Gazebo 后端的同名字段已经采用反力符号，仿真适配器直接映射并按相同流程去零。用有符号的已知方向载荷检验映射，解析接触真值单独记录。 |
| 力矩 | 核心输出按关节顺序排列的去重力补偿命令。FCI 保留其重力与摩擦补偿，Gazebo 复用当前后端的重力补偿。记录计算值、限幅后发出值和可取得的上一周期回报。验证启动首帧连续，限幅时的适应更新符合原控制律。 |
| 参数和日志 | 控制律参数沿用实机 `.conf` 的解析与校验，解析放在周期循环外。两端消费同一份已解析控制配置，姿态、台面、工具、FCI 地址及仿真物理参数由相应后端配置。统一记录周期、阶段、位姿、力参考和估计、有效角和内部角、关节命令、限幅和停止原因。 |

[原 IAC1E2 模型差分](../../../src/contact-control-franka/src/iac1_control.h) · [实机外力和周期入口](../../../src/contact-control-franka/src/cartesian_force_program.cpp) · [Gazebo 后端状态和外力](../../../src/fr3_hmfc/src/cartesian-fic1-contact-hardware.cpp) · [状态与模型快照接口](../../../src/fr3_hmfc/include/fr3_hmfc/franka_snapshot.hpp)

## 分阶段实施与验收

### 1. 冻结基线并提取控制核心

- 固定 `contact-control-franka` 的 `c8ab858`、工作区 `fd5ea7f` 和 libfranka `0.18.2` 作为迁移基线。核对历史 `020.csv`、随附配置和仓库默认配置，单独保存复现实验时实际解析的参数。
- 先为跟踪分支建立无 FCI 的逐周期回放。历史 CSV 用于核对接触时序、参考轨迹和退出行为。逐周期数值等价测试另外准备完整状态及模型求值数据，覆盖接触前、首次确认接触、稳态跟踪、限幅、失去接触、超时和周期异常。
- 提取原有单步逻辑并接回现有实机程序，保持命令行与试验入口。对相同输入比对七轴命令、角度轨迹和退出原因，阶段和限幅标志逐样本一致。对力矩用预先固定的数值容差，例如双精度回放的绝对误差 `1e-9 N·m`。回放和独立实机编译检查通过后进入仿真接入。

### 2. 接入 exp020 并建立仿真放行条件

- 在 `contact-control-franka` 中新增 ros2_control 适配器，在 `fr3_ws` 装配跟踪控制入口。复用 exp020 的机器人、装夹模型和台面。首轮使用记录姿态与接触前间隙，走完整的寻面、接触确认、零位移跟踪与退出过程。从预载启动的旧入口继续用于回归。
- 在无接触和已知载荷两种情形先验证关节顺序、工具坐标、外力符号、载荷与去重力命令、上一周期力矩和首周期时序。之后以 `50 µs` 与 `25 µs` 两档物理步长重复完整工况，控制周期目标为 `1 ms`，再加入经路径检查的短程参考。仿真可先选用试验脚本已有的 `10 mm` 短程参考。 [实机试验脚本](../../../src/contact-control-franka/scripts/iac1e2_experiment.py)
- 验收覆盖寻面超时、接触力跟踪、轨迹误差、有效角、关节走廊、最小雅可比奇异值、力矩和变化率，以及断触、陈旧状态和退出行为。先固定本工况阈值，再跑回归。exp020 的现有调节报告可复用检查项，跟踪工况的阈值按其参考和配置单独确定。
- 历史 `100 mm` 轨迹对照曾在约 `93 mm` 触及关节 4 的 `0.30 rad` 偏移限值。长行程前用当前姿态和安全边界重算可达性，先完成零位移和短程工况。 [历史轨迹核查](../1125-2-fr3-iac1-tracking-alignment/PROGRESS.md) · [现有调节验收](../../reports/zh-cn/iac1e2-exp020-regulation.md)

### 3. 使用同一版本进行实体 FR3 验证

- 记录并校验通过仿真的子模块提交、控制参数哈希、场景版本和构建依赖。实验机用自身的 FCI 环境编译同一控制器提交。
- 启用运动前由现场人员核对软件 EE、球心、工具总负载及惯量、台面法向、初始间隙、零力基线、停机条件和操作方式。实机接触刚度与力估计噪声用台架数据评估。保持原有驱动碰撞保护和实验保护逻辑，采用团队批准的力、速度、位移及力矩边界。
- 按只读采样与离线回放、空载小范围验证、低力零位移接触、短程轨迹逐步推进。每档核查接触、力跟踪、有效角、限幅、停止原因及 FCI 回调耗时，再进入下一档。实机力的判据以标定后的估计或独立测量为依据，另记录估计源、滤波、偏置和实验退出状态。
- 完成的交付应能用同一提交和同一已解析控制参数从两条现有构建入口重建，仿真与实机日志可用统一字段比较。后续控制器修改集中在 `contact-control-franka`，场景和设备接口发生变化时维护对应适配器。

## 计划阶段的决定

首版只迁移当前 IAC1E2 跟踪模式。实机测量和现场确认是进入第三阶段的前置条件，前两阶段可用已有的 exp020 模型、记录和无硬件回放开展。后续日常开发先在 `contact-control-franka` 提交控制器，再用该提交更新仿真子模块。团队复现时，先确保控制器提交可从子模块远端获取，再共享 `fr3_ws` 的子模块指针。
