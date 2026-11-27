# gazebo-fr3-hfs 场景模板

[English](../gazebo-fr3-hfs.md) | [简体中文](gazebo-fr3-hfs.md)

`gazebo-fr3-hfs` 是 `fr3_hmfc` 包内可复用的 FR3 球头接触场景。球头、台面、初态、控制器和接触参数均可单独配置。

## 快速开始

在已构建的工作区根目录运行。Gazebo 打开后，机械臂保持起始姿态，直到关闭窗口或按 Ctrl+C 结束。[启动文件](../../../src/fr3_hmfc/launch/gazebo-fr3-hfs.launch.py)

```bash
source scripts/simulation_env.sh
ros2 launch fr3_hmfc gazebo-fr3-hfs.launch.py gui:=true output_dir:="$PWD/results/gazebo-fr3-hfs"
```

默认输出到启动工作目录下的 `results/gazebo-fr3-hfs/`，内含生成的 `fr3_hfs.urdf`、`fr3_hfs.world.sdf` 和 `fr3_hfs_controllers.yaml`。使用 `gui:=false` 可无界面运行。例如，以下命令启动解析接触工况：

```bash
ros2 launch fr3_hmfc gazebo-fr3-hfs.launch.py gui:=false contact_backend:=analytic \
  output_dir:="$PWD/results/gazebo-fr3-hfs-analytic"
```

## 模型与接触

| 项目 | 默认设置 |
| --- | --- |
| 机器人与初态 | 采用官方七关节 FR3 和 Franka Hand，基座固定在世界原点。两侧手指各从闭合位置外移 **12 mm** 后固定。HFS 初态 JSON 保存实机记录首帧的七个关节角。 |
| 工具 | 工具轴连接到沿法兰 +Z **66 mm** 处的壳体外安装面。从安装面到直径 **25 mm** 的固定球头最远端为 **125 mm**。工具轴半径为 **8 mm**。沿用原工具轴和球头的标称密度，夹爪与工具总成的模型质量为 **0.759 kg**。 |
| 台面 | 水平上表面位于世界坐标系 Z **217 mm**，建模范围为 **0.50 m × 0.45 m**。 |
| 工具坐标系 | `fr3_hfs_tool_mount` 位于壳体外安装面。`fr3_hfs_software_ee` 和 `fr3_hfs_sphere_center` 分别位于法兰 +Z 方向约 **103 mm** 和 **179 mm** 处。 |
| 时间设置 | Gazebo 物理步长 **50 µs**，默认控制器管理器配置为 **5 kHz**（周期 **0.2 ms**）。 |

默认的 `native` 后端使用 Gazebo 碰撞，台面 SDF 的摩擦字段设为零。`analytic` 后端由 `Fic1Contact` 计算球面接触力，替代球头的碰撞接触，并保留其余碰撞几何。解析场景加载独立的 `fr3_hmfc/HfsHardware` 插件，使用固定总成的质量、质心和完整惯量张量。启动时生成接触插件所需的裸臂模型 `fr3_hfs_bare_model.urdf`，并将仿真时间、球心运动和法向接触力写入 `contact.csv`。默认姿态下球头与台面有间隙，法向力记录从零开始。[接触插件](../../../src/fr3_hmfc/src/cartesian-fic1-sphere-contact.cpp)

## ROS 2 接口与控制

Gazebo 生成机器人后，控制器管理器激活所选控制器。两种后端都提供七个关节力矩指令接口，以及关节位置、速度和力矩状态接口。默认启动 `joint_state_broadcaster` 并保持初始姿态。通过 `/joint_states` 读取关节状态，通过 TF 读取工具坐标系。Gazebo 桥接节点在 `/clock` 发布仿真时钟。解析接触后端还通过 ros2_control 提供 `fr3/robot_time`、`fr3/robot_model` 和 `fr3/robot_state`。`fr3_tcp` 的力和力矩按 Franka 约定，在刚度坐标系下表达机器人对环境的作用。`fr3/robot_state` 中的力和力矩字段表达环境对机器人的反作用。 [HFS 硬件插件](../../../src/fr3_hmfc/src/gazebo-fr3-hfs-hardware.cpp) · [场景装配代码](../../../src/fr3_hmfc/fr3_hmfc/gazebo_scene.py)

## 配置与构建

在 `src/fr3_hmfc/config/gazebo-fr3-hfs/` 下编辑 HFS 的配置副本：

| 文件 | 可修改内容 |
| --- | --- |
| [工具 Xacro](../../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs.urdf.xacro) | 壳体安装面、工具总长、球头半径、惯量及软件 EE。 |
| [HFS 启动文件](../../../src/fr3_hmfc/launch/gazebo-fr3-hfs.launch.py) | 两侧手指固定位置相对闭合位置的偏移量。 |
| [世界 SDF](../../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs.world.sdf) | 台面位姿、显示尺寸与碰撞尺寸。解析接触从台面位姿和碰撞盒计算平面高度，使用该后端时将台面设为水平。 |
| [初态 JSON](../../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs_initial.json) | 按关节顺序填写七个 `q_initial_rad` 角度，单位为弧度。 |
| [控制器 YAML](../../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs_controllers.yaml) | 在 `controller_manager.ros__parameters` 下设置更新频率和控制器类型。 |
| [接触 YAML](../../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs_contact.yaml) | 设置解析接触的法向刚度、阻尼和切向刚度。 |

修改配置后重新启动。首次安装时，按项目的 ROS 2 Jazzy 和 Gazebo Harmonic 环境构建工作区，已验证的依赖版本见项目 README。[构建说明](../../zh-cn/README.md#快速开始)

| 启动参数 | 用法 |
| --- | --- |
| `initial_state_file` | 指定另一个初态 JSON。 |
| `controller_config`、`controllers` | 指定控制器 YAML，以及以空格分隔的激活名单。 |
| `contact_backend` | 选择 `native` 或 `analytic`。 |
| `preload`、`friction_mu`、`tangent_disturbance` | 解析接触参数，默认均为零。设定非零预载时，初始姿态应产生相应的球头压入量。 |
| `gui`、`physics_step`、`output_dir` | 设置是否显示界面、物理步长（秒）和输出目录。 |

## 验证

原生场景已在 Gazebo 打开并发布七轴关节状态。解析接触后端通过无界面启动检查，记录到起始姿态的法向力为零。默认模型检查覆盖固定手指、工具尺寸与坐标变换、Gazebo 球头碰撞体和初始间隙。球底与台面相距 **2.05 mm**，工具轴与每侧手指碰撞体的最小横向间隙为 **3.98 mm**。脚本将 `model_validation.json` 写入运行目录。[模型检查脚本](../../../scripts/gazebo_fr3_hfs_model_check.py)

```bash
python3 scripts/gazebo_fr3_hfs_model_check.py results/gazebo-fr3-hfs
```
