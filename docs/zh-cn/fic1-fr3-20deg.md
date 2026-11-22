# FIC1 FR3 −20°：ROS 2 / Gazebo 仿真

[English](../fic1-fr3-20deg.md) | [简体中文](fic1-fr3-20deg.md)

本实验将 [MATLAB FR3 −20°工况](../../../hmfc/docs/zh-cn/fic1-fr3-20deg.md)中的 FIC1 基准移植到力矩驱动的 Gazebo 被控对象。采用 FR3 基坐标：$p=[x_b,z_b]^T$、$n=[0,1]^T$，正接触反力沿基坐标 $+Z$，世界坐标与基坐标一致。FIC1 使用真实法向；−20°表示其所属 NAC1/IAC1 对比工况的初始估计误差。

## 快速开始

先使用[构建脚本](../../scripts/build.sh)构建现有工作空间依赖，再从工作空间根目录运行：

```bash
source scripts/simulation_env.sh
git restore --source=477cb60ae1ee4105173be87454563f52228ca5e3 --worktree -- results/fic1_fr3_20deg/reference
python3 scripts/fic1_run.py --output results/fic1_repeat
python3 scripts/fic1_compare.py --run results/fic1_repeat
```

运行器启动 [fic1.launch.py](../../src/fr3_hmfc/launch/fic1.launch.py)，激活 FIC1 和关节状态广播器，记录 36 s 仿真运动并停止相关进程。末端沿平面移动 300 mm，目标法向反力为 10 N。每次实验选择新的输出目录。本次验收数据保存在 [results/fic1_fr3_20deg/gazebo](https://github.com/ANCL/fr3_ws/tree/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_20deg/gazebo)。

### 打开 Gazebo 界面

打开 Gazebo 并在完成 36 s 仿真运动后自动退出：

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
python3 scripts/fic1_run.py --gui --output results/fic1_gui
```

实验完成后，运行器自动关闭仿真。提前停止时，在启动终端按 `Ctrl+C`。

若希望 36 s 轨迹结束后继续保留 Gazebo 窗口，可直接启动：

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
ros2 launch fr3_hmfc fic1.launch.py gui:=true output_dir:="$PWD/results/fic1_gui_manual"
```

轨迹结束后，控制器保持最终参考点；退出时在启动终端按 `Ctrl+C`。上述输出路径为示例，每次运行请选择新的目录。直接 launch 使用当前终端加载的 ROS domain 和 Gazebo 分区，启动前先停止已有仿真。

## 运行方式

环境为 Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic 8.15.0、franka_description 2.9.0、libfranka 0.20.5、ros2_control 4.50.0 和 gz_ros2_control 1.2.20。精确依赖版本见 [sources.repos](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/evidence/sources.repos)。本实验添加 C++17 包 `fr3_hmfc`，复用已安装的科学计算 Python、Xacro、YAML 和绘图库。

- 默认无界面，追加 `--gui` 可在同一实验中打开 Gazebo。
- 默认物理步长为 0.0001 s，`--physics-step 0.00005` 用于半步长复测。
- 运行器为子进程选择 100–179 范围内与进程相关的 ROS domain、localhost 发现和独立 Gazebo 分区，并写入 `fic1_environment.json`。
- 运行器通过墙钟超时检测停滞。中断运行器时会停止 launch 及其遗留子进程。完成标志为 `fic1_complete.txt`。

| 输出 | 含义 |
| --- | --- |
| `fic1_controller.csv` | 物理时间、相对时间、状态、参考、加速度/力指令、指令力矩和传递力矩 |
| `fic1_contact.csv` | 实际施加的点接触力、接触点运动学及每个日志区间内的力极值 |
| `fic1_robot.urdf`、`fic1_model.urdf` | 生成的两自由度物理描述和官方七轴 libfranka 模型 |
| `fic1_world.sdf`、`fic1_controllers.yaml` | 世界、物理步长和控制器配置 |
| `fic1_validation.json`、`fic1_launch.log` | 对比指标与运行日志 |

## 机器人与环境

| 项目 | 实现 |
| --- | --- |
| 连杆 | 官方无负载 FR3 几何、质心和惯量；URDF 固定关节约简自动合并连杆 2–3 与 4–7 |
| 活动关节 | FR3 关节 2、4；标准 effort 指令及 position/velocity/effort 状态 |
| 理想锁轴 | 关节 1/3/5/7 为零、关节 6 为 $\pi/2$，使用固定关节实现 |
| 接触点 | 无负载法兰原点，按展示精度初始位置为 $[0.450,0,0.200]^T$ m |
| 参考 | $p_d:[0.550,0.200]^T\to[0.750,0.200]^T$ m，36 s 五次轨迹；初始切向误差 100 mm |
| 重力 | 世界坐标 $[0,0,-9.81]^T$ m/s²，由控制器力矩包含一次重力补偿 |
| 执行器 | 理想力矩执行；活动轴力矩限制 87 N·m、速度限制 2.62 rad/s |
| 关节与接触假设 | 理想关节、无摩擦点接触、无负载法兰；网格用于场景显示 |

启动文件由已安装的官方描述生成两个 URDF，仅在本任务的物理模型中移除关节摩擦/阻尼和机器人碰撞元素，以匹配 MATLAB 的理想关节点接触假设。上游仓库与原官方示例保持现有源码。平面用于显示，项目接触插件向 Gazebo 的 DART 物理引擎施加真实点平面作用力。

## 接触机制

令穿透量 $\delta=0.200-p_z$、法向速度为 $v_z$，[接触系统](../../src/fr3_hmfc/src/fic1_contact.cpp)施加

$$
f=\begin{cases}\max(0,k\delta-dv_z),&\delta>0,\\0,&\delta\leq0,\end{cases}
\qquad k=10^6\ \mathrm{N/m},\quad d=10^3\ \mathrm{N\,s/m}.
$$

初始压缩量为 9.98 μm，对应预载 9.98 N。刚度与阻尼沿用 MATLAB Spatial Contact 工况。该 Kelvin–Voigt 被控对象以微小法向柔顺近似刚性约束 ODE，保存的轨迹全程保持正接触。

插件根据当前物理关节状态计算法兰位置和速度，再通过 `Link::AddWorldWrench` 向连杆施加对应的世界坐标力和力矩。诊断发现，低速时 Gazebo 连杆的位姿/速度组件可连续数毫秒保持旧值，导致高刚度弹簧力出现尖峰；现实现使用精确锁轴运动学与同一步的关节状态。CSV 中记录的是实际施加到被控对象的接触力；$k_f=0$ 的 FIC1 使用恒定法向力指令。

## 接口与控制

控制链为 `FIC1 → ros2_control effort 接口 → Fic1Hardware → 标准 GazeboSimSystem → DART`。[Fic1Hardware](../../src/fr3_hmfc/src/fic1_hardware.cpp)转发标准硬件接口，并增加 `fic1_clock/time`。时间戳由接触系统直接在 Gazebo `PreUpdate` 中写入。当前版本 controller_manager 和 ResourceManager 的回调参数采用异步 ROS 时间，因此 FIC1 使用该同步状态计算轨迹并记录日志。`/clock` 继续用于 ROS 可视化。

| 接口 | 类型与方向 |
| --- | --- |
| `fr3_joint2/effort`、`fr3_joint4/effort` | 控制器 → 后端；包含重力的总关节力矩 |
| 活动轴 `/position`、`/velocity`、`/effort` | 后端 → 控制器；物理关节状态和传递力矩 |
| `fic1_clock/time` | 后端 → 控制器；物理步时间，单位 s |
| `/joint_states`、`/tf`、`/tf_static` | 标准关节和机器人状态发布；锁轴由 URDF 提供 |
| `/clock` | Gazebo → ROS；`rosgraph_msgs/msg/Clock` |
| `/controller_manager/*` | 标准控制器加载、配置、激活服务 |

[控制器模型](../../src/fr3_hmfc/include/fr3_hmfc/fic1_model.hpp)重建带理想锁轴的七轴状态，通过官方 `franka::Model` 计算 $M,c,g,J$ 和位姿，再选取关节 2/4 子矩阵与基坐标 $X/Z$ 雅可比。令 $K=J^{-1}$，

$$
\Lambda=K^TMK,\qquad\eta=K^T(c+g)-\Lambda\dot J\dot q,
$$
$$
u_p=\ddot p_d+22(\dot p_d-\dot p)+25(p_d-p),\qquad
F=\eta+\Lambda u_p-n\,10,\qquad\tau=J^TF.
$$

采用解析 $\dot J\dot q$，以及 $k_p=25$、$k_v=22$、$k_f=0$、$f_d=10$ N。控制器在激活阶段初始化力矩，并检查状态有限性、雅可比非奇异性和力矩限制。通用后端直接执行总力矩；原平台的 Franka 装饰器则由后端添加重力补偿。CSV 区分总笛卡尔力 $F$、加速度指令 $u_p$ 和关节力矩；固定法向力目标记录在配置中。

FIC2 将内禀参考转换为同一笛卡尔参考，在真实几何和相同增益下得到与 FIC1 相同的指令；本任务实现 FIC1 的笛卡尔形式。

## 参数、构建与参考生成

| 源文件 | 功能及生效方式 |
| --- | --- |
| [fic1_parameters.json](../../src/fr3_hmfc/config/fic1_parameters.json) | MATLAB 导出的初始状态和实验元数据；源工况变化后重新导出 |
| [fic1_model.hpp](../../src/fr3_hmfc/include/fr3_hmfc/fic1_model.hpp) | 本固定实验的增益、参考与控制方程；修改后重新编译 |
| [fic1_contact.cpp](../../src/fr3_hmfc/src/fic1_contact.cpp) | 接触点几何、法向力和物理步日志；修改后重新编译 |
| [fic1.launch.py](../../src/fr3_hmfc/launch/fic1.launch.py) | 官方模型转换、锁轴、世界和控制器配置；修改后重启 |
| [fic1_export_reference.m](../../scripts/fic1_export_reference.m) | 独立 MATLAB ODE 积分和模型核对数据导出 |
| [fic1_compare.py](../../scripts/fic1_compare.py)、[fic1_plot.py](../../scripts/fic1_plot.py) | 验收指标、图表和测量状态动画 |

在已初始化的基础工作空间中编译任务包：

```bash
source scripts/simulation_env.sh
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install --packages-select fr3_hmfc \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

重算 MATLAB 参考，输出写入本工作空间：

```bash
matlab -batch "addpath('scripts'); fic1_export_reference('../hmfc','results/fic1_fr3_20deg/reference')"
ros2 run fr3_hmfc fic1_model_check results/fic1_fr3_20deg/reference/fic1_model.urdf \
  results/fic1_fr3_20deg/reference/fic1_model_checks.csv
python3 scripts/fic1_compare.py
python3 scripts/fic1_plot.py
python3 scripts/fic1_collect_evidence.py
```

七轴模型 URDF 也由每次 launch 保存。MATLAB R2026b Update 1 使用 `ode45` 独立重算刚性 ODE，相对容差 $10^{-9}$、绝对容差 $10^{-11}$、最大积分步长 10 ms、输出间隔 2 ms。Gazebo 物理步长为 100 μs，控制更新和控制器/接触日志间隔均为 1 ms。每个接触日志区间还保存全部物理步的力极值。半步长复测采用 50 μs 物理步长，控制更新率保持相同。仿真时间、ROS 消息时间与墙钟时间分别记录。

## 验证内容与结果

实验前设定的验收标准为：最大笛卡尔位置差小于 1 mm、最大速度差小于 5 mm/s，50 ms 后力差小于 0.5 N。同时检查正接触、关节位置/速度/力矩限制，以及物理接触点运动学与模型运动学的一致性。参考插值使用从控制器激活开始的物理相对时间。

181 个独立 MATLAB 状态核对点的 $J,M,g,c,\dot J\dot q$ 和最终力矩全部通过，最大绝对差为 $4.62\times10^{-13}$。Gazebo 主实验覆盖 36 s，共 36,001 个控制器样本。主实验和半步长复测均通过，完整精度数据见[主实验报告](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_20deg/gazebo/fic1_validation.json)和[半步长报告](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_20deg/gazebo_half_step/fic1_validation.json)。

| 指标 | 100 μs 物理步长 | 50 μs 物理步长 |
| --- | ---: | ---: |
| 最大位置差（mm） | 0.0574 | 0.0558 |
| 最大速度差（mm/s） | 0.672 | 0.491 |
| 50 ms 后最大力差（N） | 0.0593 | 0.0292 |
| 最大力矩向量差（N·m） | 0.0578 | 0.0299 |

两个 Gazebo 步长的最大位置差为 2.11 μm，最大速度差为 0.349 mm/s。逐物理步统计显示，主实验启动阶段最大反力为 11.7 N、最小反力为 9.13 N；半步长复测最大反力为 10.8 N、最小反力为 9.57 N。两个实验激活期间的零力矩步数均为零。详见[步长对比](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_20deg/fic1_step_comparison.json)。

主实验活动轴最大速度、加速度、力矩分别为 0.319 rad/s、7.82 rad/s²、43.1 N·m。最大穿透量为 11.6 μm，最终切向跟踪误差为 0.00446 mm，最终反力为 10.0 N。差异体现了柔顺压缩和离散力矩执行的影响。结果适用于无负载、理想锁轴的 FR3 工况；七轴独立运动、负载与实机标定属于后续验证阶段。

## 仿真结果与预览

![ODE 对比](../figures/fic1_fr3_20deg/fic1_comparison.png)

![18 s 测量状态场景](../figures/fic1_fr3_20deg/fic1_scene.png)

场景与 [GIF](../figures/fic1_fr3_20deg/fic1_motion.gif)根据实际 Gazebo 关节轨迹及施加的反力，使用精确平面几何重建运动，覆盖完整的 36 s 轨迹。[媒体验证](../figures/fic1_fr3_20deg/fic1_media_validation.json)记录尺寸、解码帧数和图表路径。

曲线使用 LaTeX 文字、8 pt 主字体、3.5 in 单栏宽度及矢量 PDF，概览宽度为 7.16 in，可供 IEEE TCST 稿件排版使用。关节图展示活动轴 2/4，其余五轴在物理模型中固定。FIC1 的法向已知，增益恒定。

| 变量 | 预览 | 矢量图 |
| --- | --- | --- |
| 位置跟踪 | [PNG](../figures/fic1_fr3_20deg/fic1_position.png) | [PDF](../figures/fic1_fr3_20deg/fic1_position.pdf) |
| 速度跟踪 | [PNG](../figures/fic1_fr3_20deg/fic1_velocity.png) | [PDF](../figures/fic1_fr3_20deg/fic1_velocity.pdf) |
| 接触力 | [PNG](../figures/fic1_fr3_20deg/fic1_contact_force.png) | [PDF](../figures/fic1_fr3_20deg/fic1_contact_force.pdf) |
| 加速度指令 | [PNG](../figures/fic1_fr3_20deg/fic1_acceleration_command.png) | [PDF](../figures/fic1_fr3_20deg/fic1_acceleration_command.pdf) |
| 笛卡尔力指令 | [PNG](../figures/fic1_fr3_20deg/fic1_cartesian_force.png) | [PDF](../figures/fic1_fr3_20deg/fic1_cartesian_force.pdf) |
| 关节力矩 | [PNG](../figures/fic1_fr3_20deg/fic1_joint_torque.png) | [PDF](../figures/fic1_fr3_20deg/fic1_joint_torque.pdf) |
| 关节速度 | [PNG](../figures/fic1_fr3_20deg/fic1_joint_velocity.png) | [PDF](../figures/fic1_fr3_20deg/fic1_joint_velocity.pdf) |
| 关节位置 | [PNG](../figures/fic1_fr3_20deg/fic1_joint_position.png) | [PDF](../figures/fic1_fr3_20deg/fic1_joint_position.pdf) |

[来源清单](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_20deg/fic1_provenance.json)记录 MATLAB 源码版本、官方依赖和数据哈希。包含摩擦及连杆缓存问题的诊断数据保留在 `results/fic1_fr3_20deg/diagnostics/`，原始 CSV 采用无损压缩。[中文交接记录](../handoff/1121-1-fic1-fr3-gazebo/PROGRESS.md)记录实现决策和失败实验。

官方接口参考：[Jazzy gz_ros2_control](https://control.ros.org/jazzy/doc/gz_ros2_control/doc/index.html)、[Gazebo 8 Link API](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1Link.html)、[固定版本 libfranka 模型 API](../../src/libfranka/include/franka/model.h)。
