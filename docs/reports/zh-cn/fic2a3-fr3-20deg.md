# FR3 球头 FIC2A3 仿真

[English](../fic2a3-fr3-20deg.md) | [简体中文](fic2a3-fr3-20deg.md)

FIC2A3 跟踪平面切向位移、工具相对平面的俯仰角和法向力。本实验沿用 FIC1 `fr3_20deg` 球头工况的已知水平面、预载初态和 36 s 平移轨迹。工况名称中的 −20° 源于 IAC1 的初始估计角。 [FIC1 球头仿真](sphere-tool.md) · [FIC2A3 推导](../../../../obsidian-vault/projects/tcst26/TCST26A3.md)

## 快速开始

在已构建的工作区启动仿真。轨迹录制结束后，Gazebo 窗口保持打开，控制器继续跟踪末端参考。

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-fic2a3-sphere.launch.py gui:=true output_dir:="$PWD/results/fic2a3_gui_manual"
```

工具转向平面，同时球头保持接触。每次运行使用新的输出目录，按 `Ctrl+C` 停止。 [工作区构建脚本](../../../scripts/build.sh)

图形界面检查中，控制记录结束后 Gazebo 窗口仍保持打开，仿真时间已推进至 40.1 s。 [图形界面验证](../../../results/fic2a3_fr3_20deg/gui_check/fic2a3_gui_after_completion.json)

## 运行与输出

验证环境采用 ROS 2 Jazzy、Gazebo Harmonic、franka_ros2 3.6.1、franka_description 2.9.0 和 libfranka 0.20.5。默认物理步长为 50 μs，控制和 CSV 采样间隔均为 1 ms。批处理运行器使用独立的 ROS 域和 Gazebo 分区，记录 36 s 后关闭进程。

```bash
source scripts/simulation_env.sh
python3 scripts/fic1_run.py --fic2a3 --output results/fic2a3_fr3_20deg/repeat
python3 scripts/fic1_run.py --fic2a3 --physics-step 0.000025 --output results/fic2a3_fr3_20deg/repeat_half
python3 scripts/fic2a3_verify.py --run results/fic2a3_fr3_20deg/repeat --half-step results/fic2a3_fr3_20deg/repeat_half
python3 scripts/fic1_sphere_plot.py --fic2a3 --run results/fic2a3_fr3_20deg/repeat --figures results/fic2a3_fr3_20deg/repeat_figures
```

控制器 CSV 保存球心位置和速度、俯仰角和角速度及其参考、加速度和力指令、关节状态与力矩。接触 CSV 保存施加的反力和物理步极值。每次运行还保存生成的 URDF、世界文件、控制器 YAML 和工况配置。 [主运行控制器数据](../../../results/fic2a3_fr3_20deg/final/fic2a3_controller.csv) · [主运行接触数据](../../../results/fic2a3_fr3_20deg/final/fic2a3_contact.csv) · [主运行配置](../../../results/fic2a3_fr3_20deg/final/fic2a3_run_config.json)

## 机器人、工具与环境

| 项目 | 实现 |
| --- | --- |
| 机械臂 | 无夹爪 FR3 |
| 工具 | 球头半径 20 mm，球心沿法兰局部 $+Z$ 偏置 80 mm，连接杆与球头总质量 0.150 kg |
| 接触几何 | 平面位于基座 $z=0.200$ m，外法向 $n=e_z$，切向 $T=e_x$，表面原点 $p_0=[0.450,0,0.200]^T$ m |
| 初始条件 | FIC1 球头静止构型，$x=0.450$ m，预载 9.98 N，工具初始俯仰约 −132° |
| 任务目标 | 法向反力 10 N，切向参考移动 0.200 m，工具轴指向平面 |

物理 URDF 和控制器的带载 `RobotState` 模型使用一致的工具惯量。Gazebo 积分机械臂与刚性工具的动力学。 [工具几何与负载](sphere-tool.md#机器人工具与环境)

## 球面与平面接触

接触插件通过球心施加无摩擦反力 $fn$，并将其等效力和力矩转换到 link 7。压入量为 $\delta=z_s+r-p_z$。$\delta>0$ 时施加 $f=\max(0,k\delta-d\dot p_z)$，其余情况反力为零。刚度为 $10^6$ N/m，阻尼为 $10^3$ N s/m。无切向摩擦时，工具旋转和沿平面的平移是独立运动坐标。力曲线中的色带表示各记录区间内的物理步极值。 [球面与平面接触实现](sphere-tool.md#球面与平面接触机制)

## 接口与 FIC2A3 控制

控制器读取七个关节的位置、速度和力矩，以及同步的 `fr3/robot_time`、`fr3/robot_model` 和 `fr3/robot_state`，并经 ros2_control 写入七路力矩指令。Franka Gazebo 后端按物理 URDF 加入一次重力项。`/joint_states`、`/tf`、`/tf_static` 和 `/clock` 提供可视化与仿真时钟。适配器估算的滤波外力记录在球心处，以基坐标系表示。

内禀切向五次参考在 36 s 内从 $x_{t,d}=0.100$ m 到 $0.300$ m。控制器用 $p_d=p_0+rn+Tx_{t,d}$、$\dot p_d=T\dot x_{t,d}$ 和 $\ddot p_d=T\ddot x_{t,d}$ 转换参考。俯仰目标为 $\psi_d=\theta_s+\psi_{s,d}=-90^\circ$，其中 $\theta_s=0$，$\psi_{s,d}=-90^\circ$。实际俯仰取法兰局部 $+Z$ 轴在基座 $X/Z$ 平面上的投影角，整个记录位于同一连续角度分支。

速度映射 $A$ 对应球心 $X/Z$、工具俯仰及关节 1、3、5、7。带载模型中，俯仰雅可比及其加速度偏置与平移项共同进入控制律。从预载状态平滑过渡 1 s 后，控制器输出的去重力力矩为

$$
\tau_c=C\dot q+MA^{-1}(u-\dot A\dot q)-J_c^T n f_d.
$$

$u$ 的平移和俯仰分量均采用参考加速度前馈及比例和微分反馈，增益分别为 25 和 22。保持关节的增益为 100 和 20。法向力通道取 $k_f=0$。平移伺服同时修正柔性接触引起的法向位置与速度误差。七坐标实现保留完整惯量耦合。 [控制实现](../../../src/fr3_hmfc/include/fr3_hmfc/fic1_contact.hpp) · [俯仰运动学](../../../src/fr3_hmfc/include/fr3_hmfc/fic2a3_task.hpp)

## 配置与构建

| 来源 | 用途 |
| --- | --- |
| [FIC2A3 启动入口](../../../src/fr3_hmfc/launch/cartesian-fic2a3-sphere.launch.py) | 工况入口、图形界面、输出路径和物理步长 |
| [共用场景装配](../../../src/fr3_hmfc/fr3_hmfc/gazebo_contact.py) | 预载逆解、控制器配置和 Gazebo 世界 |
| [工况参数](../../../src/fr3_hmfc/config/cartesian-fic1-contact.yaml)与[工具 Xacro](../../../src/fr3_hmfc/config/fr3_sphere.urdf.xacro) | FIC1 基础工况及物理工具 |
| [控制器插件](../../../src/fr3_hmfc/src/cartesian-fic1-contact-controller.cpp) | 启动过渡、限值、采样和完成标记 |
| [验收脚本](../../../scripts/fic2a3_verify.py)与[绘图脚本](../../../scripts/fic1_sphere_plot.py) | 验收报告、LaTeX 曲线与实测状态回放 |

启动参数和模型修改在重启后生效。修改 C++ 后重新编译并加载工作区环境。

```bash
source scripts/simulation_env.sh
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install --packages-select fr3_hmfc --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
```

## 验证与结果

两组仿真分别记录 36,001 个同步控制样本，均通过全程 9.5–10.5 N 法向反力、连接杆与末端网格正间隙及七关节位置、速度、力矩和力矩变化率检查。验收脚本根据生成的机器人模型独立重建俯仰，核对内禀参考转换，并检查 8 s 后的俯仰误差和角速度误差，阈值分别为 1 mrad 和 1 mrad/s。

| 指标 | 50 μs 主运行 | 25 μs 检查 |
| --- | ---: | ---: |
| 最小 / 最大反力（N） | 9.73 / 10.1 | 9.85 / 10.0 |
| 8 s 后最大笛卡尔位置误差（μm） | 26.2 | 26.2 |
| 8 s 后最大笛卡尔速度误差（μm/s） | 12.5 | 12.5 |
| 最终切向 / 笛卡尔位置误差（μm） | 11.6 / 15.3 | 11.6 / 15.3 |
| 8 s 后最大俯仰误差（rad） | $1.46\times10^{-4}$ | $1.46\times10^{-4}$ |
| 最终俯仰误差（rad） | $5.88\times10^{-5}$ | $5.88\times10^{-5}$ |
| 最大球头压入量 / 分离量（μm） | 10.0 / 0 | 10.0 / 0 |
| 法兰 / 连接杆最小间隙（mm） | 79.6 / 22.1 | 79.6 / 22.1 |
| 末端碰撞网格连续间隙下界（mm） | 35.6 | 35.6 |
| 保持关节最大偏差（rad） | $2.76\times10^{-4}$ | $2.84\times10^{-4}$ |
| 任务映射最小奇异值 | 0.107 | 0.107 |
| 限幅样本数 | 0 | 0 |

物理步长减半后，球心位置最大差异为 2.28 μm，俯仰最大差异为 $1.29\times10^{-5}$ rad。末端网格连续间隙下界综合了各采样时刻的官方碰撞网格顶点高度和采样间运动上界。 [主运行验收](../../../results/fic2a3_fr3_20deg/final/fic2a3_validation.json) · [半步长验收](../../../results/fic2a3_fr3_20deg/half_step/fic2a3_validation.json) · [步长对照](../../../results/fic2a3_fr3_20deg/fic2a3_step_comparison.json) · [源码和数据哈希](../../../results/fic2a3_fr3_20deg/fic2a3_provenance.json)

Release 构建、控制器生命周期回归和带载工具夹具均通过。对 50 个带载状态进行独立方向差分，俯仰速度和加速度偏置的最大核对误差分别为 $6.99\times10^{-12}$ rad/s 和 $1.06\times10^{-9}$ rad/s²。 [模型与控制器夹具](../../../results/fic2a3_fr3_20deg/fic2a3_model_contract.log)

## 结果预览

![球心位置跟踪](../../figures/fic2a3_fr3_20deg/fic2a3_position.png)

![工具俯仰与角速度跟踪](../../figures/fic2a3_fr3_20deg/fic2a3_pitch.png)

![接触力及估计值](../../figures/fic2a3_fr3_20deg/fic2a3_contact_force.png)

实测状态回放根据主运行的关节数据重建机械臂和工具。 [实测回放](../../figures/fic2a3_fr3_20deg/fic2a3_motion.gif) · [18 s 场景](../../figures/fic2a3_fr3_20deg/fic2a3_scene.png) · [媒体验证](../../figures/fic2a3_fr3_20deg/fic2a3_media_validation.json)

| 物理量 | 预览 | 矢量图 |
| --- | --- | --- |
| 位置跟踪 | [PNG](../../figures/fic2a3_fr3_20deg/fic2a3_position.png) | [PDF](../../figures/fic2a3_fr3_20deg/fic2a3_position.pdf) |
| 速度跟踪 | [PNG](../../figures/fic2a3_fr3_20deg/fic2a3_velocity.png) | [PDF](../../figures/fic2a3_fr3_20deg/fic2a3_velocity.pdf) |
| 俯仰及角速度 | [PNG](../../figures/fic2a3_fr3_20deg/fic2a3_pitch.png) | [PDF](../../figures/fic2a3_fr3_20deg/fic2a3_pitch.pdf) |
| 接触力及估计值 | [PNG](../../figures/fic2a3_fr3_20deg/fic2a3_contact_force.png) | [PDF](../../figures/fic2a3_fr3_20deg/fic2a3_contact_force.pdf) |
| 加速度指令 | [PNG](../../figures/fic2a3_fr3_20deg/fic2a3_control_input.png) | [PDF](../../figures/fic2a3_fr3_20deg/fic2a3_control_input.pdf) |
| 关节力矩 | [PNG](../../figures/fic2a3_fr3_20deg/fic2a3_joint_torque.png) | [PDF](../../figures/fic2a3_fr3_20deg/fic2a3_joint_torque.pdf) |
| 关节速度 | [PNG](../../figures/fic2a3_fr3_20deg/fic2a3_joint_velocity.png) | [PDF](../../figures/fic2a3_fr3_20deg/fic2a3_joint_velocity.pdf) |
| 关节位置 | [PNG](../../figures/fic2a3_fr3_20deg/fic2a3_joint_position.png) | [PDF](../../figures/fic2a3_fr3_20deg/fic2a3_joint_position.pdf) |
| 保持关节与任务映射 | [PNG](../../figures/fic2a3_fr3_20deg/fic2a3_posture.png) | [PDF](../../figures/fic2a3_fr3_20deg/fic2a3_posture.pdf) |
| 压入量与间隙 | [PNG](../../figures/fic2a3_fr3_20deg/fic2a3_clearance.png) | [PDF](../../figures/fic2a3_fr3_20deg/fic2a3_clearance.pdf) |

曲线采用 LaTeX 文字排版，输出 3.50 in 单栏或 7.16 in 双栏宽度的矢量 PDF。 [任务交接](../../handoff/1124-1-fic2a3-fr3-gazebo/PROGRESS.md)
