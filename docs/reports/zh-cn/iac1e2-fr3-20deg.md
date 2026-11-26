# IAC1E2 FR3 球头轨迹跟踪

[English](../iac1e2-fr3-20deg.md) | [简体中文](iac1e2-fr3-20deg.md)

FR3 在线估计水平接触面的法向，同时跟踪球心运动并调节法向反力。IAC1E2 采用 $k_f=1$，沿用 IAC1 的球头工具。两个工况的初始有效法向误差分别为 −20° 和 0°。[IAC1 基线](iac1-fr3-20deg.md) · [IAC1E2 设计](../../../../hmfc/docs/zh-cn/TCST26-1104.md#iac1e2)

## 快速开始

在已构建的工作区运行以下命令。36 s 记录结束后 Gazebo 窗口保持打开，按 Ctrl+C 停止。

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-iac1e2-sphere.launch.py gui:=true output_dir:="$PWD/results/iac1e2_sphere_gui_manual"
```

默认初始角度为 −20°。运行 0° 工况时追加 `initial_angle_deg:=0`，并指定单独的输出目录。球头沿平面运动并保持末端位置。每次运行使用新的输出目录。GUI 验证在记录结束后观察到 Gazebo 窗口仍打开，场景时间从 36 s 继续推进到 37 s。[GUI 验证记录](../../../results/iac1e2_fr3_20deg/gui_check/iac1e2_gui_after_completion.json)

## 运行方式与输出

已验证的环境采用 ROS 2 Jazzy、Gazebo Harmonic 8.15.0、franka_ros2 3.6.1、franka_description 2.9.0 和 libfranka 0.20.5。默认物理步长为 50 μs，控制和日志间隔为 1 ms，均以仿真时钟计。无界面运行脚本隔离各自的 ROS 域和 Gazebo 分区，并在记录结束后退出。

```bash
source scripts/simulation_env.sh
angle=-20
run="results/iac1e2_reproduction/${angle#-}deg"
python3 scripts/fic1_run.py --iac1e2 --initial-angle-deg "$angle" --output "$run/gazebo"
python3 scripts/fic1_run.py --iac1e2 --initial-angle-deg "$angle" --physics-step 0.000025 --output "$run/half_step"
python3 scripts/fic1_sphere_plot.py --iac1e2 --curves-only --run "$run/gazebo" --figures "$run/figures"
```

将 `angle` 设为 `0`，可从正确法向和 100 mm 切向跟踪误差起步。控制器在激活时用内部角抵消动量修正，使初始有效角为零。

控制器 CSV 记录参考值、位置速度、关节状态与力矩、任务指令、力反馈及三个估计信号。接触 CSV 记录实际施加的反力、每个日志间隔内的反力极值和工具间隙。启动脚本保存生成的 URDF、SDF、YAML 和运行配置。

## 机器人、工具与接触

| 项目 | 设置 |
| --- | --- |
| 机器人 | 控制器跟踪球心 $X/Z$ 坐标并保持五个关节坐标。 |
| 球头 | 半径 20 mm，球心沿法兰局部 $+Z$ 偏置 80 mm，工具总质量 0.150 kg。 |
| 接触面与反力 | 水平面位于 $z=0.200$ m。沿基座 $+Z$ 的单边无摩擦弹簧阻尼反力采用 $10^6$ N/m 刚度和 $10^3$ N s/m 阻尼。 |
| 初态 | $x=0.450$ m，初速度为零。球面压入 9.98 μm，对应 9.98 N 预载。 |
| 参考值 | $x_d$ 按 36 s 五次曲线从 0.550 m 移至 0.750 m。$z_d=0.220$ m，$f_d=10$ N。 |

Gazebo 积分刚体模型。接触插件在球头处施加球面反力，并独立于控制器记录该反力。[球头与接触实现](sphere-tool.md)

## 接口与控制

`iac1e2_controller` 通过 ros2_control 读取同步的 `fr3/robot_time`、`fr3/robot_model`、`fr3/robot_state` 及关节状态，写入七个不含重力的力矩指令。Gazebo 后端补偿重力，并用 5 Hz 关节力矩残差滤波估计带载球心处的外力。滤波器由仿真预载初始化。基座坐标系下有符号的竖直分量作为 $f_m$，同时供力律和估计器使用。测量轴由该水平面工况确定。

令 $b=A^{-1}e_1$ 选取任务映射 $A$ 的球心 $X$ 方向，$w=Mb$。有效角为 $\bar\theta=\hat\theta-\gamma w^T\dot q$，其中 $\gamma=0.2$。其在 $X/Z$ 平面中的估计法向为 $\bar n=[-\sin\bar\theta,\cos\bar\theta]^T$。法向力指令为 $u_f=f_d+k_f(f_d-f_m)$。首秒将竖直预载混合到 $-\bar n u_f$，并逐步切入笛卡尔加速度指令。运动增益为 $k_p=25$、$k_v=22$，保持关节的增益为 100 和 20。

内部角速度采用实际下发的不含重力指令 $\tau_c$ 和模型科氏项 $c$。

$$
\dot{\hat\theta}=\gamma\left[b^T(\tau_c-c)+\dot w^T\dot q-f_m\sin\bar\theta\right].
$$

程序以相邻采样的 $w$ 差分与上一采样速度的内积累计动量行变化项，其余项按机器人时钟间隔积分。[接触控制律](../../../src/fr3_hmfc/include/fr3_hmfc/fic1_contact.hpp) · [估计器](../../../src/fr3_hmfc/include/fr3_hmfc/iac1_estimator.hpp)

## 参数与构建

| 来源 | 用途 |
| --- | --- |
| [IAC1E2 入口](../../../src/fr3_hmfc/launch/cartesian-iac1e2-sphere.launch.py) | 界面开关、输出及物理步长 |
| [IAC1E2 YAML](../../../src/fr3_hmfc/config/cartesian-iac1e2-sphere.yaml) | 控制器选择与力反馈增益 |
| [共用启动脚本](../../../src/fr3_hmfc/fr3_hmfc/gazebo_contact.py)与[工况参数](../../../src/fr3_hmfc/config/cartesian-fic1-contact.yaml) | 预载、场景、接口及物理设置 |
| [球头 Xacro](../../../src/fr3_hmfc/config/fr3_sphere.urdf.xacro) | 工具几何及惯量 |
| [控制插件](../../../src/fr3_hmfc/src/cartesian-fic1-contact-controller.cpp) | 采样、力矩限制、力测量和日志 |

修改 C++ 后重新构建，修改启动或参数后重启。[完整构建脚本](../../../scripts/build.sh)

```bash
source scripts/simulation_env.sh
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install --packages-select fr3_hmfc --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
```

## 验证与结果

### 初始误差 −20°

−20° 工况的 50 μs 和 25 μs 运行均通过接触、关节与力矩、姿态、工具间隙、力控制律和角度收敛检查。验收采用物理步内的反力极值。主运行最终切向误差为 3.12 μm，最终反力为 10.0 N。[Gazebo 主运行验收](../../../results/iac1e2_fr3_20deg/gazebo/iac1e2_validation.json) · [半步长验收](../../../results/iac1e2_fr3_20deg/half_step/iac1e2_validation.json) · [跨平台结果及阈值](iac1e2-gazebo-matlab.md)

### 初始估计 0°

两次运行均保持 36 s 接触，且各记录 36,001 个控制样本。50 μs 和 25 μs 运行的最大有效角漂移分别为 0.000725° 和 0.000745°。刚性 MATLAB ODE 的有效角保持在零点。

| 工况及步长 | 反力最小值（N） | 反力最大值（N） | 末端切向误差（μm） | 力矩限幅采样 |
| --- | ---: | ---: | ---: | ---: |
| 50 μs | 9.73 | 10.1 | 3.12 | 0 |
| 25 μs | 9.85 | 10 | 3.11 | 0 |

## 结果预览

![Gazebo 球心 X、Z 方向的位置跟踪误差](../../figures/iac1e2_fr3_20deg/iac1e2_position_error.png)

有符号的位置跟踪误差取参考位置减去实测球心位置。稳态法向误差约为 10 μm，对应 10 N 反力下的球面接触压入量。

![Gazebo 球心位置和参考位置](../../figures/iac1e2_fr3_20deg/iac1e2_position.png)

![Gazebo 实际接触反力、估计力和目标力](../../figures/iac1e2_fr3_20deg/iac1e2_contact_force.png)

![有效角、内部估计角和动量修正](../../figures/iac1e2_fr3_20deg/iac1e2_adaptation.png)

| 信号 | −20° | 0° |
| --- | --- | --- |
| 位置跟踪误差 | [PNG](../../figures/iac1e2_fr3_20deg/iac1e2_position_error.png) · [PDF](../../figures/iac1e2_fr3_20deg/iac1e2_position_error.pdf) | [PNG](../../figures/iac1e2_fr3_0deg/iac1e2_position_error.png) · [PDF](../../figures/iac1e2_fr3_0deg/iac1e2_position_error.pdf) |
| 位置 | [PNG](../../figures/iac1e2_fr3_20deg/iac1e2_position.png) · [PDF](../../figures/iac1e2_fr3_20deg/iac1e2_position.pdf) | [PNG](../../figures/iac1e2_fr3_0deg/iac1e2_position.png) · [PDF](../../figures/iac1e2_fr3_0deg/iac1e2_position.pdf) |
| 速度 | [PNG](../../figures/iac1e2_fr3_20deg/iac1e2_velocity.png) · [PDF](../../figures/iac1e2_fr3_20deg/iac1e2_velocity.pdf) | [PNG](../../figures/iac1e2_fr3_0deg/iac1e2_velocity.png) · [PDF](../../figures/iac1e2_fr3_0deg/iac1e2_velocity.pdf) |
| 接触力 | [PNG](../../figures/iac1e2_fr3_20deg/iac1e2_contact_force.png) · [PDF](../../figures/iac1e2_fr3_20deg/iac1e2_contact_force.pdf) | [PNG](../../figures/iac1e2_fr3_0deg/iac1e2_contact_force.png) · [PDF](../../figures/iac1e2_fr3_0deg/iac1e2_contact_force.pdf) |
| 运动和力指令 | [PNG](../../figures/iac1e2_fr3_20deg/iac1e2_control_input.png) · [PDF](../../figures/iac1e2_fr3_20deg/iac1e2_control_input.pdf) | [PNG](../../figures/iac1e2_fr3_0deg/iac1e2_control_input.png) · [PDF](../../figures/iac1e2_fr3_0deg/iac1e2_control_input.pdf) |
| 关节力矩 | [PNG](../../figures/iac1e2_fr3_20deg/iac1e2_joint_torque.png) · [PDF](../../figures/iac1e2_fr3_20deg/iac1e2_joint_torque.pdf) | [PNG](../../figures/iac1e2_fr3_0deg/iac1e2_joint_torque.png) · [PDF](../../figures/iac1e2_fr3_0deg/iac1e2_joint_torque.pdf) |
| 关节速度 | [PNG](../../figures/iac1e2_fr3_20deg/iac1e2_joint_velocity.png) · [PDF](../../figures/iac1e2_fr3_20deg/iac1e2_joint_velocity.pdf) | [PNG](../../figures/iac1e2_fr3_0deg/iac1e2_joint_velocity.png) · [PDF](../../figures/iac1e2_fr3_0deg/iac1e2_joint_velocity.pdf) |
| 关节位置 | [PNG](../../figures/iac1e2_fr3_20deg/iac1e2_joint_position.png) · [PDF](../../figures/iac1e2_fr3_20deg/iac1e2_joint_position.pdf) | [PNG](../../figures/iac1e2_fr3_0deg/iac1e2_joint_position.png) · [PDF](../../figures/iac1e2_fr3_0deg/iac1e2_joint_position.pdf) |
| 自适应参数 | [PNG](../../figures/iac1e2_fr3_20deg/iac1e2_adaptation.png) · [PDF](../../figures/iac1e2_fr3_20deg/iac1e2_adaptation.pdf) | [PNG](../../figures/iac1e2_fr3_0deg/iac1e2_adaptation.png) · [PDF](../../figures/iac1e2_fr3_0deg/iac1e2_adaptation.pdf) |

[绘图脚本](../../../scripts/fic1_sphere_plot.py) · [控制器数据](../../../results/iac1e2_fr3_20deg/gazebo/iac1e2_controller.csv) · [实际接触数据](../../../results/iac1e2_fr3_20deg/gazebo/iac1e2_contact.csv) · [配对结果及 0° 数据](ac1e2-iac1e2-comparison.md)
