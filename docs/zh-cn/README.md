# Franka FR3 — ROS 2 / Gazebo 运动与力控制

[English](../../README.md) | [简体中文](README.md)

## 项目概述

本工作空间基于 ROS 2 Jazzy、Gazebo Harmonic 以及官方 Franka FR3 描述和动力学，验证 [TCST26-1104](../../../hmfc/docs/zh-cn/TCST26-1104.md)中的控制器。当前包含原七轴基础平台、理想锁轴 FIC1 基准，以及具备离线真实 FR3 后端配置的七个活动关节 FIC1 控制器。

| 仿真 | 机器人与接触 | 用途 |
| --- | --- | --- |
| 官方基础平台 | 单台无负载七轴 FR3，无夹爪 | 官方阻抗示例、重力保持、状态/模型及外力接口 |
| FIC1 FR3 −20° | 关节 2/4 运动、其余五轴理想锁定，单侧柔顺法兰点平面接触 | 独立 Gazebo 物理积分与 MATLAB 刚性 ODE 比较 |
| 七轴 FIC1 | 七轴活动、五个姿态坐标受控保持、柔顺法兰接触 | Gazebo 与真实后端配置采用同一插件和去重力力矩接口 |
| FIC1 球形工具 | 七轴活动、刚性球头与连接杆、柔顺球面平面接触 | 带载 TCP 控制、物理接触及工具/腕部间隙 |
| IAC1 球形工具 −20° | 与 FIC1 相同的七轴球头及柔顺接触 | 法向在线估计和 MATLAB 刚性 ODE 对照 |

FIC1 和 IAC1 共用 `src/fr3_hmfc`，五个上游仓库保持固定版本。基础平台现有的展示补丁是唯一上游修改。

## 快速开始

在工作空间根目录初始化子模块并构建：

```bash
git submodule update --init --recursive
./scripts/build.sh
source scripts/simulation_env.sh
git restore --source=477cb60ae1ee4105173be87454563f52228ca5e3 --worktree -- results/fic1_fr3_20deg/reference
python3 scripts/fic1_run.py --output results/fic1_repeat
python3 scripts/fic1_compare.py --run results/fic1_repeat
```

如需 Gazebo 图形界面，改用独立输出目录运行：

```bash
python3 scripts/fic1_run.py --gui --output results/fic1_gui
```

运行器激活 FIC1、记录完整 36 s 实验并停止子进程。每次选择新输出目录。运行器为每次实验选择独立 ROS domain 和 Gazebo 分区。[FIC1 文档](fic1-fr3-20deg.md)提供模型假设、参考生成、接口与绘图方法。

运行七轴实机适配实验，并直接比较 hmfc 已有 ODE：

```bash
python3 scripts/fic1_run.py --seven-axis --output results/fic1_preload_repeat
python3 scripts/fic1_seven_compare.py --run results/fic1_preload_repeat
```

[七轴说明](fic1-offline-hardware.md)提供离线实机配置、半步长/无接触检查、启动差异和七轴曲线。

运行新增刚性球形工具接触实验：

```bash
source scripts/simulation_env.sh
ros2 launch fr3_hmfc fic1_sphere.launch.py gui:=true output_dir:="$PWD/results/fic1_sphere_gui_manual"
```

轨迹结束后窗口保持打开。[球形工具说明](sphere-tool.md)提供已审核几何、带载模型、复现命令、接触/间隙验证与全部必要曲线。无界面运行使用 `python3 scripts/fic1_run.py --spherical-tool --output results/fic1_sphere_repeat`。

原官方示例单独运行：

```bash
source scripts/simulation_env.sh
ros2 launch franka_gazebo_bringup visualize_franka_robot.launch.py
# 停止前一个 launch 后再启动阻抗示例。
ros2 launch franka_gazebo_bringup gazebo_franka_arm_example_controller.launch.py controller:=joint_impedance_example_controller
```

阻抗示例追加 `rviz:=false 'gz_args:=-r -s empty.sdf'` 可无界面运行。基础平台环境采用 domain 83、localhost 发现与专用 Gazebo 分区。

运行 −20° 初始法向误差的 IAC1 球头工况。

```bash
source scripts/simulation_env.sh
ros2 launch fr3_hmfc iac1_sphere.launch.py gui:=true output_dir:="$PWD/results/iac1_sphere_gui_manual"
```

复现与绘图命令见 [IAC1 球头仿真](iac1-fr3-20deg.md)。

## 项目结构

```text
src/fr3_hmfc/                 FIC1/IAC1 控制器、物理时间适配、接触系统与 launch
src/franka_ros2/              固定版本官方 ROS 2 栈及现有展示补丁
src/franka_description/       官方 FR3 几何与惯量
src/libfranka/                官方离线模型库
src/gz_ros2_control/          标准 Gazebo / ros2_control 集成
src/ros2_control/             固定版本控制框架
scripts/                     构建、FIC1 参考/运行/对比/绘图/来源工具及基础平台探针
config/                      受版本控制的构建包清单
results/fic1_fr3_20deg/       MATLAB 参考、理想锁轴验收及诊断数据
results/fic1_fr3_preload_startup/  预载匹配七轴运行、硬件配置与接口证据
results/fic1_fr3_offline_hardware/  原七轴启动对照归档
docs/                        双语仿真与接口文档、图表和动画
docs/handoff/                中文任务计划与进度
evidence/                    原基础平台验证及固定版本记录
```

## 仿真文档

- [IAC1 球形工具 −20°：接触、估计和 MATLAB 对照](iac1-fr3-20deg.md)
- [FIC1 刚性球形工具：接触、验证与预览](sphere-tool.md)
- [七轴 FIC1 与 FR3 离线实机适配](fic1-offline-hardware.md)

- [FIC1 FR3 −20°：运行、建模、接口和结果](fic1-fr3-20deg.md)
- [官方基础平台控制与动力学接口](INTERFACES.md)
- [FIC1 任务进度](../handoff/1121-1-fic1-fr3-gazebo/PROGRESS.md)
- [原部署计划](PLAN.md)与[进度](PROGRESS.md)

## 仿真结果

### IAC1 球形工具 −20°

两组 36 s Gazebo 运行均持续保持球头接触。初始角误差 −20° 在 1.58 s 后保持在 ±1° 内，MATLAB ODE 为 1.43 s。8 s 后，主运行与 ODE 的位置最大差为 15.6 μm，速度最大差为 13.3 μm/s。[完整结果](iac1-fr3-20deg.md)

### FIC1 刚性球形工具

已审核的半径20 mm球头固定在距法兰80 mm处，七轴模型包含工具质量和球心 TCP。50/25 μs物理步长的两次36 s运行均通过验收：主实验接触力9.73–10.1 N，最终切向误差3.10 μm，两步长轨迹最大差0.874 μm。最小法兰/杆间隙为79.6/22.1 mm，覆盖网格采样间运动的末端间隙下界为36.4 mm。七轴限值检查均通过，限幅与离面均为零。[双语报告与曲线](sphere-tool.md) · [实际 Gazebo 接触场景](../figures/fic1_spherical_tool/gazebo_contact_closeup.png) · [主实验验收](../../results/fic1_spherical_tool/final/fic1_validation.json)。

### 七轴 FIC1 离线实机适配

同一个 `Fic1SevenController` 共享库通过七轴 Gazebo 接触运行与官方硬件离线接口检查。预载匹配支撑使完整 36 s 保持正接触：接触力为 9.58–10.1 N，离面间隙和力矩/变化率限幅次数均为零。上一指令状态与实际发送力矩完全一致，最大姿态偏差为 $6.65\times10^{-5}$ rad。保留原 1 s 运动平滑时，与 hmfc 已有 ODE 的全程最大位置差为 28.3 mm；8 s 后最大位置/速度差为 0.0111 mm / 0.00419 mm/s，2 s 后最大力差为 0.00121 N。

项目后端负责一次重力补偿、同步 `robot_time`、预载支撑接管和 `tau_J_d` 上一实际指令镜像，并统一估计外力符号。真实配置组合官方硬件宏，加载完全相同的控制器插件。[完整双语说明与七轴曲线](fic1-offline-hardware.md) · [运动 GIF](../figures/fic1_fr3_preload_startup/motion.gif) · [主实验验收](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_preload_startup/final/fic1_validation.json) · [离线接口](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_preload_startup/offline_contract.json)。


### FIC1 FR3 −20°

2026-11-21 独立 MATLAB ODE 与两次完整 Gazebo 实验通过了预设验收。FIC1 使用真实法向，$k_p=25$、$k_v=22$、$k_f=0$，目标反力 10 N，保留原 36 s 五次轨迹。末端从 $[0.450,0,0.200]^T$ m 出发，目标为 $[0.750,0,0.200]^T$ m。−20°标识 MATLAB 对比工况，FIC1 采用已知几何。

| 相对 MATLAB ODE 的指标 | 100 μs 物理步长 | 50 μs 物理步长 |
| --- | ---: | ---: |
| 最大笛卡尔位置差（mm） | 0.0574 | 0.0558 |
| 最大笛卡尔速度差（mm/s） | 0.672 | 0.491 |
| 50 ms 后最大力差（N） | 0.0593 | 0.0292 |

181 个动力学及控制律核对点的最大绝对差为 $4.62\times10^{-13}$。每次 Gazebo 实验含 36,001 个同步 1 ms 控制器样本。主实验全程正接触，最终切向误差为 0.00446 mm、反力为 10.0 N，活动关节状态和力矩满足限制。两种物理步长间最大位置差为 2.11 μm。精确样本数、软件版本、标识和原始数据保留完整精度。

![FIC1 Gazebo 与 ODE 对比](../figures/fic1_fr3_20deg/fic1_comparison.png)

[测量状态动画](../figures/fic1_fr3_20deg/fic1_motion.gif) · [完整曲线与矢量 PDF](fic1-fr3-20deg.md#仿真结果与预览) · [主实验验收](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_20deg/gazebo/fic1_validation.json) · [源码与数据清单](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_20deg/fic1_provenance.json)

柔顺被控对象采用无摩擦点平面弹簧阻尼接触，初始预载为 9.98 N。Gazebo 物理引擎对力矩驱动机器人进行独立积分。接触点采用物理关节状态保留低速精度，控制器使用同步物理时间。[详细文档](fic1-fr3-20deg.md)说明这些实现选择与刚性 ODE 的差异。

#### 结果图表与动画

下列图表提供 PNG 预览和用于论文排版的矢量 PDF。FIC1 使用已知法向和固定增益，图表对应关节 2/4 的运动与接触过程。

| 检查量 | 预览 | 矢量图 |
| --- | --- | --- |
| 位置跟踪 | [PNG](../figures/fic1_fr3_20deg/fic1_position.png) | [PDF](../figures/fic1_fr3_20deg/fic1_position.pdf) |
| 速度跟踪 | [PNG](../figures/fic1_fr3_20deg/fic1_velocity.png) | [PDF](../figures/fic1_fr3_20deg/fic1_velocity.pdf) |
| 接触力跟踪 | [PNG](../figures/fic1_fr3_20deg/fic1_contact_force.png) | [PDF](../figures/fic1_fr3_20deg/fic1_contact_force.pdf) |
| 加速度控制输入 | [PNG](../figures/fic1_fr3_20deg/fic1_acceleration_command.png) | [PDF](../figures/fic1_fr3_20deg/fic1_acceleration_command.pdf) |
| 笛卡尔力控制输入 | [PNG](../figures/fic1_fr3_20deg/fic1_cartesian_force.png) | [PDF](../figures/fic1_fr3_20deg/fic1_cartesian_force.pdf) |
| 关节力矩 | [PNG](../figures/fic1_fr3_20deg/fic1_joint_torque.png) | [PDF](../figures/fic1_fr3_20deg/fic1_joint_torque.pdf) |
| 关节速度 | [PNG](../figures/fic1_fr3_20deg/fic1_joint_velocity.png) | [PDF](../figures/fic1_fr3_20deg/fic1_joint_velocity.pdf) |
| 关节位置 | [PNG](../figures/fic1_fr3_20deg/fic1_joint_position.png) | [PDF](../figures/fic1_fr3_20deg/fic1_joint_position.pdf) |

![测量状态重建场景](../figures/fic1_fr3_20deg/fic1_scene.png)

![Gazebo 测量轨迹动画](../figures/fic1_fr3_20deg/fic1_motion.gif)

场景与 GIF 根据 Gazebo 实测关节状态和接触力重建，覆盖完整 36 s 轨迹。原始数据为[控制器 CSV](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_20deg/gazebo/fic1_controller.csv)和[接触 CSV](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_20deg/gazebo/fic1_contact.csv)，对比基准为 [MATLAB ODE CSV](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_20deg/reference/fic1_ode.csv)；[绘图脚本](../../scripts/fic1_plot.py)生成图表与动画，[比较脚本](../../scripts/fic1_compare.py)生成验收报告。

### 官方基础平台

2026-11-19 基础平台验证了 Gazebo/RViz 显示、关节阻抗激活、重力保持、模型/状态接口和已知外力实验。2026-11-21 原有 19 个包清理重编译通过，用时 204 s。构建脚本现同时选择 `fr3_hmfc`，该包已完成独立编译和仿真验收。

| 检查 | 已保存结果 |
| --- | --- |
| 官方阻抗 | 仿真 17.3 s，最大关节速度 0.544 rad/s；[报告](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/evidence/impedance.json) |
| 重力保持 | 官方零指令控制器，仿真 5.84 s，漂移可忽略；[报告](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/evidence/gravity-hold.json) |
| 动力学 | $M,c,g$、位姿和雅可比有限，$M$ 正定；[报告](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/evidence/model-validation.json) |
| 外力符号 | 施加世界 +Z 30 N 后，基坐标估计 Z 中位数为 −30.0 N；[报告](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/evidence/wrench-validation.json) |
| GUI 与 TF | [Gazebo](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/evidence/impedance-gazebo.png)、[RViz](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/evidence/impedance-rviz.png)，已检查世界到法兰 TF |
| 清理重编译 | 源码路径、模型和动态库检查；[安装记录](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/evidence/rebuild-validation.txt) |

基础平台 Franka 后端添加重力补偿，并提供合成 Franka 状态和残差外力估计。FIC1 的通用两轴后端接收总力矩，接触系统记录实际施加的力。七轴 FIC1 适配器采用官方重力后端，并将估计外力统一为环境施加于机器人的方向。这些约定详见各自接口文档。原配置为 1 ms 物理步长、1000 Hz 控制更新；基础平台话题记录包含重复时间戳和最大 19 ms 间隔。硬实时运行、实机与工具/负载标定属于后续设备验证阶段。

[现有展示补丁](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/patches/0001-visualization-gazebo-model.patch)改用官方仿真 URDF、将 RViz 坐标设为 `world` 并移除重复关节状态发布器。补丁已提交在 franka_ros2 子模块的 `local/fr3-simulation` 分支；迁移该固定提交到另一台机器时，需要可访问且包含该提交的仓库。停止时 Gazebo 可能进入 launch 的 SIGTERM 退出阶段；FIC1 运行器还会清理其遗留子进程。

## 仿真目录

| 仿真 | 工况与时间配置 | 运行命令 | 输出目录 | 结果 |
| --- | --- | --- | --- | --- |
| IAC1 球形工具 | 初始误差 −20°，物理步长 50 μs，控制周期 1 ms，时长 36 s | `python3 scripts/fic1_run.py --iac1 --output results/iac1_repeat` | `results/iac1_repeat/` | [ODE 对照](iac1-fr3-20deg.md#验证与结果) |
| FIC1 球形工具 | 七轴活动；50 μs物理步长、1 ms控制、36 s | `python3 scripts/fic1_run.py --spherical-tool --output results/fic1_sphere_repeat` | `results/fic1_sphere_repeat/` | [验收结果](../../results/fic1_spherical_tool/final/fic1_validation.json) |
| 七轴 FIC1 | 七轴活动、100 μs 物理步长、1 ms 控制、36 s | `python3 scripts/fic1_run.py --seven-axis --output results/fic1_preload_repeat` | `results/fic1_preload_repeat/` | [验收结果](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_preload_startup/final/fic1_validation.json) |
| FIC1 主实验 | FR3 −20°；物理步长 100 μs，控制周期 1 ms，时长 36 s | `python3 scripts/fic1_run.py --output results/fic1_repeat` | `results/fic1_repeat/` | [已验收主实验](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_20deg/gazebo/fic1_validation.json) |
| FIC1 半步长实验 | 相同控制与参考，物理步长 50 μs | `python3 scripts/fic1_run.py --physics-step 0.00005 --output results/fic1_half_repeat` | `results/fic1_half_repeat/` | [已验收半步长实验](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_20deg/gazebo_half_step/fic1_validation.json) |
| 官方关节阻抗 | 无夹爪七轴 FR3，自由空间运动 | `ros2 launch franka_gazebo_bringup gazebo_franka_arm_example_controller.launch.py controller:=joint_impedance_example_controller` | `evidence/ros-logs/` | [基础平台报告](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/evidence/impedance.json) |

控制器实验数据保存在 `results/<实验名>/`，后处理脚本保存在 `scripts/`，双语报告、图表和动画保存在 `docs/`。`results/`、`evidence/` 和 `patches/` 是由 Git 忽略的本地目录。历史数据链接指向固定提交。新运行在本地生成数据，图表和动画保留在当前文档中。构建读取 [config/build-packages.txt](../../config/build-packages.txt)，并自动创建 `evidence/` 保存日志。快速开始中的恢复命令取回已有的对比参考数据。如需在首次检出后取回全部历史数据和补丁，执行：

```bash
git restore --source=477cb60ae1ee4105173be87454563f52228ca5e3 --worktree -- results evidence patches
```

## 项目文档

- [控制器设计（TCST26-1104）](../../../hmfc/docs/zh-cn/TCST26-1104.md)
- [MATLAB 仿真项目](../../../hmfc/docs/zh-cn/README.md)
- [FIC1 模型、接口、参数与复现](fic1-fr3-20deg.md)
- [基础平台接口](INTERFACES.md)

### 版本与安装

| 组件 | 已验证版本 |
| --- | --- |
| Ubuntu / 架构 | 24.04.5 LTS / x86_64 |
| ROS / Gazebo | Jazzy / Harmonic，gz-sim 8.15.0 |
| franka_ros2 / franka_description | 3.6.1 / 2.9.0 |
| libfranka | 0.20.5 |
| ros2_control / gz_ros2_control | 4.50.0 / 1.2.20 |
| realtime_tools / Pinocchio / ros_gz | 3.10.1 / 4.1.0 / 1.0.25 |
| GCC / CMake | 13.3.0 / 3.28.3 |

精确提交见 [sources.repos](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/evidence/sources.repos)，二进制版本见 [key-packages.txt](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/evidence/key-packages.txt)，原 apt 清单见 [required-apt-packages.txt](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/evidence/required-apt-packages.txt)。构建限制为两个包工作进程、每个最多两个编译任务。单臂仿真复用官方库，可选移动底盘、相机和夹爪包保留在本次构建选择之外。
