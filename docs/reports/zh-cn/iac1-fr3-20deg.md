# IAC1：FR3 球头接触与 −20° 初始法向误差

[English](../iac1-fr3-20deg.md) | [简体中文](iac1-fr3-20deg.md)

IAC1 沿用FIC1 球面平面工况。机械臂在预载接触下静止启动，初始有效法向误差为 −20°。MATLAB 对照采用 `fr3_20deg` 刚性接触 ODE。[Gazebo 工况](sphere-tool.md) · [MATLAB 基准](../../../../hmfc/docs/zh-cn/fic1-fr3-20deg.md)

## 快速开始

在已构建的工作空间中运行 36 s 轨迹，运行结束后 Gazebo 窗口保持打开。

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-iac1-sphere.launch.py gui:=true output_dir:="$PWD/results/iac1_sphere_gui_manual"
```

球头沿平面移动，随后保持最终参考。按 `Ctrl+C` 停止。每次使用新的输出目录，并先停止同一 Gazebo 分区中较早启动的实例。

直接运行 GUI 命令并完成录制后，Gazebo 窗口在世界时间 49.5 s 时仍保持显示。[GUI 验证](../../../results/iac1_fr3_20deg/iac1_gui_after_completion.txt)

## 运行方式与输出

已验证的环境为 ROS 2 Jazzy、Gazebo Harmonic、franka_ros2 3.6.1、franka_description 2.9.0 和 libfranka 0.20.5。两组物理步长为 50 μs 和 25 μs，控制与记录的仿真时间间隔均为 1 ms。批处理运行器为每次实验分配独立的 ROS 域和 Gazebo 分区，录制完成后停止其进程。

```bash
source scripts/simulation_env.sh
run=results/iac1_reproduction
python3 scripts/fic1_run.py --iac1 --output "$run/gazebo"
python3 scripts/fic1_run.py --iac1 --physics-step 0.000025 --output "$run/half_step"
matlab -batch "addpath('scripts'); iac1_export_reference('../hmfc','$run/reference')"
python3 scripts/iac1_verify.py --run "$run/gazebo" --half-step "$run/half_step" --ode "$run/reference/iac1_ode.csv"
python3 scripts/fic1_sphere_plot.py --run "$run/gazebo" --ode "$run/reference/iac1_ode.csv"
```

`iac1_controller.csv` 记录关节、任务坐标与估计器状态，`iac1_contact.csv` 记录物理步反力极值和间隙。运行还保存生成的 URDF、世界、控制器 YAML 和配置。验证脚本输出各次运行的 `iac1_validation.json`，以及含数据哈希的 `iac1_comparison.json`。导出脚本用 MATLAB R2026b Update 1 运行原版 IAC1 ODE，向本工作空间写入参考结果。`results/` 下的原始数据保存在本地。

## 机器人、工具与环境

| 项目 | 设置 |
| --- | --- |
| 机器人 | 任务坐标为球心 $X/Z$ 和五个保持初始姿态的关节坐标。 |
| 工具 | 球半径 20 mm，球心沿法兰局部 $+Z$ 偏置 80 mm，工具总质量 0.150 kg。 |
| 平面 | 箱体上表面位于 $z=0.200$ m。正接触反力沿基座 $+Z$。 |
| 接触 | 无摩擦单侧弹簧阻尼，$k=10^6$ N/m，$d=10^3$ N s/m。 |
| 初态 | 球心 $x=0.450$ m，$z$ 为 0.220 m 减去 9.98 μm 预载压缩量。关节速度为零。 |
| 参考 | $x_d$ 在 36 s 内按五次多项式由 0.550 m 变化到 0.750 m，$z_d=0.220$ m，$f_d=10$ N。 |
| 增益 | $k_p=25$、$k_v=22$、$k_f=0$、$\gamma=0.20$。关节姿态增益为 100 和 20。 |

球头接触模型计算工具反力，并把力和相应的力矩移算至第 7 连杆。Gazebo 积分机械臂和固定工具的运动。场景、预载平衡和 1 s 平滑启动沿用 FIC1 设置。[球头接触模型](sphere-tool.md)

## 接口与 IAC1 控制

`iac1_controller` 是 `Fic1Controller` 的 IAC1 实例，通过 ros2_control 读取同步的 Franka 状态和模型，并下发去重力关节力矩。Gazebo 后端补偿带载模型的重力。适配器利用经 5 Hz 滤波的关节力矩残差，估算球心处的外部力和力矩。IAC1 取外力三个分量的范数作为标量 $f_m$。接触插件独立记录施加的反力，用于验证。

令 $A$ 将 $\dot q$ 映射至七维任务坐标速度，$b=A^{-1}e_1$，其中 $e_1$ 选取球心 $X$ 坐标。该方向的任务动量为 $m_x=w^T\dot q$，其中 $w=Mb$。估计量满足 $\beta=-\gamma m_x$、$\bar\theta=\hat\theta+\beta$，$X/Z$ 平面上的估计法向为 $\bar n=[-\sin\bar\theta,\cos\bar\theta]^T$。激活时令 $\hat\theta=\bar\theta_0-\beta_0$。平滑启动将名义预载支撑逐步过渡到 $-f_d\bar n$，同时平滑引入任务加速度命令。

在这组坐标下，IAC1 更新律为

$$
\dot{\hat\theta}=\gamma\left[b^T(\tau_c-c)+\dot w^T\dot q - f_m\sin\bar\theta\right],
$$

其中 $\tau_c$ 是实际下发的去重力力矩，$c$ 是带载模型的科氏力矩向量。每个控制周期用 $(w_k-w_{k-1})^T\dot q_{k-1}$ 积分由构型变化引起的动量项，其余项用前一采样值和机器人时间增量积分。更新使用模型、关节状态和标量估算力。运动跟踪、姿态保持、平滑启动及关节指令限制均沿用 FIC1。[IAC1 推导](../../../../hmfc/docs/TCST26-1104.md#iac-1-task-space-control-uncertain-surface-angle)

## 配置与构建

| 源文件 | 用途 |
| --- | --- |
| [cartesian-iac1-sphere.launch.py](../../../src/fr3_hmfc/launch/cartesian-iac1-sphere.launch.py) | IAC1 启动入口及界面、步长、输出目录选项 |
| [fr3_sphere.urdf.xacro](../../../src/fr3_hmfc/config/fr3_sphere.urdf.xacro)、[cartesian-fic1-contact.yaml](../../../src/fr3_hmfc/config/cartesian-fic1-contact.yaml) | 共用工具与接触工况 |
| [iac1_estimator.hpp](../../../src/fr3_hmfc/include/fr3_hmfc/iac1_estimator.hpp)、[fic1_contact.hpp](../../../src/fr3_hmfc/include/fr3_hmfc/fic1_contact.hpp) | 自适应增益、初始角，以及七维任务坐标运动和力指令 |
| [iac1_export_reference.m](../../../scripts/iac1_export_reference.m)、[iac1_verify.py](../../../scripts/iac1_verify.py)、[fic1_sphere_plot.py](../../../scripts/fic1_sphere_plot.py) | MATLAB 参考导出、验证与绘图 |

使用完整构建脚本初始化新工作空间。控制器代码修改后，重新构建再启动仿真。[完整构建脚本](../../../scripts/build.sh)

```bash
source scripts/simulation_env.sh
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install --packages-select fr3_hmfc --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
```

## 验证与结果

MATLAB ODE 从初始时刻就施加完整控制律，使用精确的标量反力，并将无载两关节 FR3 的法兰约束于平面。Gazebo 则使用 1 s 平滑启动、估算标量反力，并以带载模型控制球心。对照以控制器激活时刻为起点，将 ODE 竖直坐标加上 20 mm 球半径。球头在柔顺模型中的压入量因此保留在位置差中。

两组物理步长均完成 36 s 轨迹和 36,001 次控制采样，全程保持正接触，无力矩限幅。关节位置、速度和力矩均通过限值检查。两组工况的腕部网格连续间隙下界均为 36.3 mm，连接杆最小间隙均为 22.1 mm。50 μs 和 25 μs 的最终切向跟踪误差分别为 3.12 μm 和 3.11 μm。

| 指标 | 50 μs 主运行 | 25 μs 验证 |
| --- | ---: | ---: |
| 物理步反力范围（N） | 9.18–10.1 | 9.18–10.0 |
| 姿态保持关节全程最大偏差（rad） | 0.0342 | 0.0341 |
| 2 s 后姿态保持关节最大偏差（rad） | 0.00601 | 0.00599 |
| 有效角持续进入 ±1° 的时间（s） | 1.58 | 1.58 |
| 与 ODE 的有效角最大差（°） | 0.952 | 0.925 |
| 与 ODE 的全程位置最大差（mm） | 28.9 | 28.9 |
| 与 ODE 的全程速度最大差（mm/s） | 79.5 | 79.5 |
| 与 ODE 的全程反力最大差（N） | 1.81 | 1.69 |
| 8 s 后与 ODE 的位置最大差（μm） | 15.6 | 15.7 |
| 8 s 后与 ODE 的速度最大差（μm/s） | 13.3 | 13.3 |
| 2 s 后与 ODE 的反力最大差（N） | 0.108 | 0.108 |

ODE 有效角在 1.43 s 后保持在 ±1° 内。刚性 ODE 的初始反力为 11.5 N，从目标上方趋近 10 N。Gazebo 在 9.98 N 预载下启动，反力在适应过程中降至 9.18 N，再回到 10 N。若直接套用 FIC1 全程反力下限 9.5 N 和姿态容差 0.01 rad，启动段会超出门槛。IAC1 验收检查全程正接触，姿态容差 0.01 rad 从 2 s 起检查，并结合下述反力对照。

物理步长减半后，球心轨迹最大变化 53.5 μm，有效角最大变化 0.054°。主运行的有效角与角度方程积分结果最多相差 0.0605°。2 s 后，标量力估计与实际反力最多相差 0.014 N。

位置及速度对照自 8 s 起采用 1 mm 和 5 mm/s 的门槛，力极值自 2 s 起采用 0.5 N 的门槛。Gazebo 同时验证持续正接触、关节限值、间隙、指令连续性和有效角收敛。角度检查包括 MATLAB 对照，以及用 Gazebo 实际反力积分得到的有效角变化。物理步长对照采用相同的 1 ms 控制周期。

本地证据包括[主运行](../../../results/iac1_fr3_20deg/gazebo/iac1_validation.json)、[半步长运行](../../../results/iac1_fr3_20deg/half_step/iac1_validation.json)、[对照与哈希](../../../results/iac1_fr3_20deg/iac1_comparison.json)、[重算的 MATLAB 数据](../../../results/iac1_fr3_20deg/reference/iac1_ode.csv)和[带载模型及控制器夹具](../../../results/iac1_fr3_20deg/iac1_fixture_sphere.log)。

## 结果预览

![球心位置跟踪与法向偏差](../../figures/iac1_fr3_20deg/iac1_position.png)

![IAC1 有效角、内部角和动量修正](../../figures/iac1_fr3_20deg/iac1_adaptation.png)

![标量估算力、实际反力及 MATLAB 参考](../../figures/iac1_fr3_20deg/iac1_contact_force.png)

[关节状态回放](../../figures/iac1_fr3_20deg/iac1_motion.gif) · [18 s 场景](../../figures/iac1_fr3_20deg/iac1_scene.png)

![轨迹执行过程中 Gazebo 中的球头接触](../../figures/iac1_fr3_20deg/iac1_gazebo_contact.png)

| 信号 | 预览 | 矢量 PDF |
| --- | --- | --- |
| 位置 | [PNG](../../figures/iac1_fr3_20deg/iac1_position.png) | [PDF](../../figures/iac1_fr3_20deg/iac1_position.pdf) |
| 速度 | [PNG](../../figures/iac1_fr3_20deg/iac1_velocity.png) | [PDF](../../figures/iac1_fr3_20deg/iac1_velocity.pdf) |
| 接触力 | [PNG](../../figures/iac1_fr3_20deg/iac1_contact_force.png) | [PDF](../../figures/iac1_fr3_20deg/iac1_contact_force.pdf) |
| 运动与力控制输入 | [PNG](../../figures/iac1_fr3_20deg/iac1_control_input.png) | [PDF](../../figures/iac1_fr3_20deg/iac1_control_input.pdf) |
| 关节力矩 | [PNG](../../figures/iac1_fr3_20deg/iac1_joint_torque.png) | [PDF](../../figures/iac1_fr3_20deg/iac1_joint_torque.pdf) |
| 关节速度 | [PNG](../../figures/iac1_fr3_20deg/iac1_joint_velocity.png) | [PDF](../../figures/iac1_fr3_20deg/iac1_joint_velocity.pdf) |
| 关节位置 | [PNG](../../figures/iac1_fr3_20deg/iac1_joint_position.png) | [PDF](../../figures/iac1_fr3_20deg/iac1_joint_position.pdf) |
| 自适应参数 | [PNG](../../figures/iac1_fr3_20deg/iac1_adaptation.png) | [PDF](../../figures/iac1_fr3_20deg/iac1_adaptation.pdf) |
| 姿态与间隙 | [姿态](../../figures/iac1_fr3_20deg/iac1_posture.png) · [间隙](../../figures/iac1_fr3_20deg/iac1_clearance.png) | [姿态](../../figures/iac1_fr3_20deg/iac1_posture.pdf) · [间隙](../../figures/iac1_fr3_20deg/iac1_clearance.pdf) |
