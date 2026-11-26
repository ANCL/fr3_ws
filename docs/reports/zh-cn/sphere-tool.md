# FIC1：FR3 刚性球形工具与平面接触

[English](../sphere-tool.md) | [简体中文](sphere-tool.md)

本实验基于[FIC1 离线实机适配架构](../../zh-cn/fic1-offline-hardware.md)，增加法兰固定的刚性球头与连接杆。工具安装几何经用户审核通过后开展接触实现。相同的 `Fic1Controller` 在基坐标系 $X/Z$ 控制球心，另五个关节坐标保持姿态。水平平面高度为 $z=0.200$ m，环境施加在工具上的反力沿基坐标系 $+Z$。

## 快速开始

在已构建工作空间中运行轨迹，并在结束后保持 Gazebo 打开：

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-fic1-sphere.launch.py gui:=true output_dir:="$PWD/results/fic1_sphere_gui_manual"
```

铜色球头沿平面运动，法兰与连接杆保持在平面上方。按 `Ctrl+C` 结束。同一分区已有直接 launch 时，先停止再运行，并选择新输出目录。新工作空间通过[完整构建脚本](../../../scripts/build.sh)初始化。

## 运行方式与输出

验证环境使用 ROS 2 Jazzy、Gazebo Harmonic、franka_ros2 3.6.1、franka_description 2.9.0 和 libfranka 0.20.5。默认物理步长50 μs，控制和 CSV 采样间隔为1 ms。轨迹持续36 s，直接 launch 在此后继续保持最终参考。目标实时因子1属于仿真器配置，控制器计算时间实测值列于结果表。

```bash
source scripts/simulation_env.sh
python3 scripts/fic1_run.py --output results/fic1_sphere_repeat
python3 scripts/fic1_run.py --physics-step 0.000025 --output results/fic1_sphere_half_repeat
python3 scripts/fic1_sphere_verify.py --run results/fic1_sphere_repeat --half-step results/fic1_sphere_half_repeat
python3 scripts/fic1_sphere_plot.py --run results/fic1_sphere_repeat
```

运行器选择独立 ROS domain/Gazebo 分区，记录实验并结束子进程。输出包括 `fic1_controller.csv`、`fic1_contact.csv`、生成的 URDF/世界/YAML、精确配置和 `fic1_validation.json`；验证脚本补充步长比较及源码/数据哈希。这些本地文件存于 Git 忽略的 `results/` 目录。

查看已审核的静态工具预览：

```bash
source scripts/simulation_env.sh
export ROS_DOMAIN_ID=86 GZ_PARTITION=fr3_sphere_preview
ros2 launch fr3_hmfc sphere_preview.launch.py gui:=true output_dir:="$PWD/results/sphere_preview_manual"
```

静态预览采用前一实验的初始姿态。接触实验根据球心位置与预载重新求解初始配置。

## 机器人、工具与环境

| 项目 | 实现 |
| --- | --- |
| 机器人 | 官方七活动关节 FR3，无夹爪 |
| 工具连接链 | `fr3_link8` → `fr3_tool_stem` → `fr3_tool_ball`，固定连接 |
| 球头 | 半径20 mm；球心沿法兰局部 $+Z$ 偏置80 mm |
| 连接杆 | 半径8 mm；长度70 mm；与球体重叠10 mm |
| 工具伸出 | 法兰至球面最远端100 mm |
| 工具质量 | 球头0.100 kg；杆0.050 kg；合计0.150 kg |
| 法兰坐标系下工具质心 | $[0,0,0.065]^T$ m |
| 质心处惯量 | 轴对称：$I_{xx}=I_{yy}=1.05\times10^{-4}$、$I_{zz}=1.76\times10^{-5}$ kg m² |
| 接触平面 | 可视盒体顶面，$z=0.200$ m；$x\in[0.25,0.95]$ m、$y\in[-0.225,0.225]$ m |
| 初态 | 球心 $x=0.450$ m、$z=0.220$ m 减9.98 μm预载压入量；关节速度为零 |
| 初始活动角 | $q_2=0.286$ rad、$q_4=-2.02$ rad；其余坐标沿用既有姿态 |

尺寸与质量采用仿真设计值。惯量由均匀实心球/圆柱公式及平行轴定理合成。项目自有 [Xacro](../../../src/fr3_hmfc/config/fr3_sphere.urdf.xacro)包装已安装的官方描述，上游源保持固定版本。生成的物理模型包含工具刚体惯量；干净裸臂模型加 `RobotState` 载荷字段为控制器提供等效模型。

## 球面与平面接触机制

令 $p_b$ 为球心、$r$ 为球半径、$n=[0,0,1]^T$，球面接触点为 $p_c=p_b-rn$。压入量与反力满足

$$
\delta=z_s+r-p_{b,z},\qquad
f=\begin{cases}\max(0,k\delta-d\dot p_{b,z}),&\delta>0,\\0,&\delta\leq0,\end{cases}
$$

其中 $k=10^6$ N/m、$d=10^3$ N s/m。工具采用刚体模型，罚函数表示法向接触柔顺性，切向接触无摩擦。法向反力作用线经过球心，接触插件将其力旋量平移到 link7 并施加给 Gazebo 被控对象。Gazebo 积分机器人和工具的运动。接触响应由该插件提供，可视表面标记接触平面；生成的模型由接触插件计算反力。

`fic1_contact.csv` 记录几何球心状态、施加力、物理步力极值、法兰高度、物理步杆部间隙最小值和关节速度界。世界坐标系下的接触点位于球面，法兰保持在平面上方。

## 接口与 FIC1 控制

信号链为控制器 → 七个 ros2_control effort 接口 → 本地适配器 → 官方 Franka Gazebo 后端 → 带载机器人动力学。控制器读取关节位置/速度/力矩和同步的 `fr3/robot_time`、`fr3/robot_model`、`fr3/robot_state` 接口。`/joint_states`、`/tf`、`/tf_static` 和桥接 `/clock` 支持可视化与仿真时间。

`F_T_EE` 将 TCP 平移至球心，`m_total`、`F_x_Ctotal`、`I_total` 提供工具组合载荷，位姿、雅可比、质量、科里奥利和重力计算均采用这些字段。官方后端从完整物理 URDF 计算重力并补偿一次。控制器发送去重力力矩，`tau_J_d` 镜像上一实际发送指令。本地适配器根据带载模型计算外力矩残差，采用5 Hz滤波并映射为球心处力旋量，`fr3_tcp` 在球坐标系表达该估计。

任务坐标为球心 $X/Z$ 与五个保持关节。保留原五次参考：期望 $x$ 在36 s内从0.550 m移至0.750 m；实际初始 $x=0.450$ m，产生100 mm初始跟踪误差。法向参考为 $p_{b,z,d}=0.220$ m。增益保持 $k_p=25$、$k_v=22$、$k_f=0$，姿态增益100/20，目标反力10 N；采用既有1 s平滑激活与9.98 N预载匹配支撑。[FIC1 理论](../../../../hmfc/docs/zh-cn/TCST26-1104.md)给出运动与力控制律，本实验使用其七坐标实现和柔顺接触模型。

## 参数、构建与配置生效

| 源文件 | 功能 |
| --- | --- |
| [fr3_sphere.urdf.xacro](../../../src/fr3_hmfc/config/fr3_sphere.urdf.xacro) | 已审核工具几何与惯量 |
| [cartesian-fic1-sphere.launch.py](../../../src/fr3_hmfc/launch/cartesian-fic1-sphere.launch.py) | 独立球头入口，默认50 μs物理步长 |
| [gazebo_contact.py](../../../src/fr3_hmfc/fr3_hmfc/gazebo_contact.py) | 模型生成、载荷提取、初始逆解、ros2_control 与世界 |
| [sphere_tool.hpp](../../../src/fr3_hmfc/include/fr3_hmfc/sphere_tool.hpp) | Franka 状态中的工具/载荷字段 |
| [cartesian-fic1-contact-controller.cpp](../../../src/fr3_hmfc/src/cartesian-fic1-contact-controller.cpp) / [fic1_contact.hpp](../../../src/fr3_hmfc/include/fr3_hmfc/fic1_contact.hpp) | 共用控制器插件、限值与任务动力学 |
| [cartesian-fic1-contact-hardware.cpp](../../../src/fr3_hmfc/src/cartesian-fic1-contact-hardware.cpp) / [cartesian-fic1-sphere-contact.cpp](../../../src/fr3_hmfc/src/cartesian-fic1-sphere-contact.cpp) | 时间/状态适配、带载外力估计与球面接触 |
| [fic1_sphere_verify.py](../../../scripts/fic1_sphere_verify.py) / [fic1_sphere_plot.py](../../../scripts/fic1_sphere_plot.py) | 验收、来源哈希、曲线与回放 |

工作空间初始化后，C++修改通过以下命令重建：

```bash
source scripts/simulation_env.sh
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install --packages-select fr3_hmfc --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
```

模型与启动配置修改后重启生效。球头入口采用 Gazebo；实物工具标定与 FCI 操作属于设备验证阶段。原法兰与理想锁轴入口保持各自默认配置。

## 验证内容与结果

两次验收运行均完成36 s、36,001个同步控制器样本；关节位置、速度、指令/总力矩及力矩变化率检查均通过。全程保持正接触，离面、限幅和上一指令状态误差均为零。

| 指标 | 50 μs 主实验 | 25 μs 复核 |
| --- | ---: | ---: |
| 物理步最小接触力（N） | 9.73 | 9.85 |
| 物理步最大接触力（N） | 10.1 | 10 |
| 最终切向误差（mm） | 0.0031 | 0.0031 |
| 最终笛卡尔位置误差（mm） | 0.0105 | 0.0105 |
| 最大球面压入（μm） | 10 | 10 |
| 最小法兰间隙（mm） | 79.6 | 79.6 |
| 物理步最小杆部间隙（mm） | 22.1 | 22.1 |
| 连续末端网格间隙下界（mm） | 36.4 | 36.4 |
| 最大姿态偏差（rad） | 7.58e-05 | 7.77e-05 |
| 最小映射奇异值 | 0.116 | 0.116 |
| 限幅样本数 | 0 | 0 |
| 上一指令状态误差（N m） | 0 | 0 |
| 控制器计算时间中位数（μs） | 157 | 140 |

两个步长的球心位置最大差为0.874 μm。主实验2 s后外力估计误差最大为0.00635 N。法向位置包含约10 μm的接触压入量，表中分别列出最终切向误差与完整笛卡尔位置误差。

最初100 μs诊断运行完成相同轨迹，反力为9.48–10.1 N，最小值略低于冻结的9.5 N验收阈值。该数据及失败验收报告保留在 `results/fic1_spherical_tool/gazebo`。在保持增益、参考和控制周期的条件下，将物理步长细化至50/25 μs后通过原阈值。

网格间隙采用官方 link4–7 STL 顶点，在每个1 ms控制样本处计算；再以保守可达半径乘关节速度和的界，覆盖采样间运动。速度极值包含全部物理步，杆部间隙与力极值在每个物理步计算。接触点全程位于可视有限表面范围内，从而区分采样几何与连续间隙下界。

构建、Python/URDF检查、原默认控制器回归与实际球头控制器插件夹具均通过。50个带载状态中，显式工具 URDF 与等效 `RobotState` 模型的最大差为 $8.88\times10^{-16}$，球心 Jdot 方向导数最大差为 $4.57\times10^{-13}$。插件通过预载/指令连续性、平滑激活、再激活及时间/快照/关节限值故障注入检查；原181点模型退化和50点Jdot夹具也通过。

本地证据：[主实验](../../../results/fic1_spherical_tool/final/fic1_validation.json)、[半步长](../../../results/fic1_spherical_tool/half_step/fic1_validation.json)、[步长比较](../../../results/fic1_spherical_tool/step_comparison.json)、[源码/数据哈希](../../../results/fic1_spherical_tool/sphere_provenance.json)、[球头模型/插件夹具](../../../results/fic1_spherical_tool/sphere_model_contract.txt)、[默认夹具](../../../results/fic1_spherical_tool/default_model_contract.txt)。本实验直接评价新增工具工况，并用成对物理步长进行数值验证。

## 模型与结果预览

![球心位置跟踪](../../figures/fic1_spherical_tool/position.png)

![接触力与滤波估计](../../figures/fic1_spherical_tool/contact_force.png)

力图上半部分放大工作区间，下半部分显示滤波估计完整启动过程；色带表示每个记录间隔内的物理步力极值。

![实际 Gazebo 球面平面接触](../../figures/fic1_spherical_tool/gazebo_contact_closeup.png)

图为25 μs运行中的实际 Gazebo 场景，显示球头接触及杆/腕间隙。[完整场景](../../figures/fic1_spherical_tool/gazebo_contact.png)取自50 μs运行。[实测状态回放](../../figures/fic1_spherical_tool/motion.gif)采用七个记录关节，并在计算球心处绘制球体。[媒体验证](../../figures/fic1_spherical_tool/media_validation.json)记录121帧完整解码与运动学一致性。

| 量 | 预览 | 矢量图 |
| --- | --- | --- |
| 位置跟踪 | [PNG](../../figures/fic1_spherical_tool/position.png) | [PDF](../../figures/fic1_spherical_tool/position.pdf) |
| 速度跟踪 | [PNG](../../figures/fic1_spherical_tool/velocity.png) | [PDF](../../figures/fic1_spherical_tool/velocity.pdf) |
| 接触力与估计 | [PNG](../../figures/fic1_spherical_tool/contact_force.png) | [PDF](../../figures/fic1_spherical_tool/contact_force.pdf) |
| 加速度控制输入 | [PNG](../../figures/fic1_spherical_tool/control_input.png) | [PDF](../../figures/fic1_spherical_tool/control_input.pdf) |
| 关节力矩 | [PNG](../../figures/fic1_spherical_tool/joint_torque.png) | [PDF](../../figures/fic1_spherical_tool/joint_torque.pdf) |
| 关节速度 | [PNG](../../figures/fic1_spherical_tool/joint_velocity.png) | [PDF](../../figures/fic1_spherical_tool/joint_velocity.pdf) |
| 关节位置 | [PNG](../../figures/fic1_spherical_tool/joint_position.png) | [PDF](../../figures/fic1_spherical_tool/joint_position.pdf) |
| 姿态与任务映射 | [PNG](../../figures/fic1_spherical_tool/posture.png) | [PDF](../../figures/fic1_spherical_tool/posture.pdf) |
| 压入与间隙 | [PNG](../../figures/fic1_spherical_tool/clearance.png) | [PDF](../../figures/fic1_spherical_tool/clearance.pdf) |

图表采用 LaTeX 文字、3.50 in单栏或7.16 in双栏图幅及矢量 PDF。[任务交接](../../handoff/1121-4-fr3-spherical-tool/PROGRESS.md)记录决策与完成证据。
