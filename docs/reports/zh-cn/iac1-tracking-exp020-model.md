# FR3 IAC1 tracking exp020 Gazebo 模型

[English](../iac1-tracking-exp020-model.md) | [简体中文](iac1-tracking-exp020-model.md)

本场景从实机 `020.csv` 首帧重建FR3、夹持工具和接触台面，用于确认初始几何和 ROS 2 接口。完整实验参数见[工况对齐方案](experiment-alignment.md)。

## 快速开始

在已构建的本工作区根目录运行。Gazebo 保持打开，机械臂停在记录的起始姿态。关闭窗口或按 Ctrl+C 退出。

```bash
source scripts/simulation_env.sh
ros2 launch fr3_hmfc fr3_exp020_template.launch.py gui:=true output_dir:="$PWD/results/iac1_tracking_exp020/model"
```

`gui:=false` 启用无界面模式，启动文件仍会输出展开的 URDF、世界和控制器配置。若在独立工作树构建，可先加载已有工作区的依赖，再构建本包：

```bash
source /home/zichen24/Workspace/fr3_ws/scripts/simulation_env.sh
colcon build --base-paths src/fr3_hmfc --packages-select fr3_hmfc --symlink-install
source install/local_setup.bash
```

## 模型和信号

| 项目 | 实现 |
| --- | --- |
| FR3 | 官方描述的七个转动关节，基座固定在世界原点。关节初态逐项取自 `020.csv` 首帧。 |
| 工具总成 | 法兰连接件、夹爪壳体、两只固定手指、工具杆和蓝色球头。工具止挡距法兰约 **63 mm**，球头直径 **15 mm**，球心距法兰 **235.5 mm**，沿法兰 +Z。 |
| 软件 EE | `fr3_exp020_software_ee` 位于法兰 +Z **103.4 mm**，球心由 `fr3_exp020_sphere_center` 单独表示。两者均可通过 TF 读取。 |
| 台面 | 水平上表面位于世界 Z **165 mm**，长 **0.50 m**、宽 **0.45 m**；台面范围为场景近似。球头、工具和台面均有 Gazebo 碰撞形状。 |
| 模型假设 | 把装夹后的工具总成视为刚性体。夹爪与工具杆的外廓和惯量为近似，模型总载荷质量暂取 **0.806 kg**。台面接触使用 Gazebo 碰撞，台面摩擦字段设为零。 |
| 仿真与 ROS | Gazebo 物理步长 **50 μs**，控制管理器更新周期 **1 ms**。标准 `gz_ros2_control` 在 effort 接口空闲时保持初始姿态，广播 `/joint_states`。本场景用于姿态保持与模型核查，IAC1 tracking 接触试验属于后续阶段。 |

[工具 Xacro](../../../src/fr3_hmfc/config/fr3_iac1_tracking_exp020.urdf.xacro) · [首帧关节角与来源哈希](../../../src/fr3_hmfc/config/iac1_tracking_exp020_initial.json) · [台面与场景](../../../src/fr3_hmfc/config/iac1_tracking_exp020.world.sdf) · [模板启动文件](../../../src/fr3_hmfc/launch/fr3_exp020_template.launch.py) · [exp020 实验启动文件](../../../src/fr3_hmfc/launch/iac1_tracking_exp020.launch.py)

## 在新工况复用 exp020 模板

`fr3_exp020_template.launch.py` 可以直接启动，也可以由新工况的 launch 包含。它从同一套 Xacro 和 SDF 装配 **165 mm** 台面、直径 **15 mm** 的球头、以及软件 EE 和球心两个 TF。默认使用 exp020 首帧姿态和关节状态广播器。现有 `iac1_tracking_exp020.launch.py` 使用同一装配流程，并保留原有调节和摩擦参数。

| Launch 参数 | 用法 |
| --- | --- |
| `initial_state_file` | 初态 JSON 的路径。`q_initial_rad` 按关节 1 至 7 的顺序给出七个弧度值。 [默认初态](../../../src/fr3_hmfc/config/iac1_tracking_exp020_initial.json) |
| `controller_config`、`controllers` | 控制器 YAML 的路径，以及以空格分隔的激活名单。把两者一起传入，YAML 在 `controller_manager.ros__parameters` 下注册对应类型。 [默认 YAML](../../../src/fr3_hmfc/config/iac1_tracking_exp020_controllers.yaml) |
| `contact_backend` | `native` 使用 Gazebo 碰撞，并提供关节 effort 命令与位置、速度、力矩状态。`analytic` 使用现有球面接触律、带载模型和外力估计，额外提供 `fr3/robot_time`、`fr3/robot_model`、`fr3/robot_state`，并写入 `contact.csv`。 |
| `preload`、`friction_mu`、`tangent_disturbance` | 解析接触的参数，默认均为零。设置非零预载时，初始关节角应同时给出对应的球面压入量。 |
| `gui`、`physics_step`、`output_dir` | 控制是否显示 Gazebo、物理步长和生成文件位置。为不同工况指定各自的输出目录。 |

例如，在自有 ROS 2 包中准备 `config/initial.json`、`config/controllers.yaml` 和所需控制器。下面示例选用带载模型与外力估计的解析接触后端。

```python
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    config = Path(get_package_share_directory('my_experiment')) / 'config'
    template = (Path(get_package_share_directory('fr3_hmfc')) /
                'launch/fr3_exp020_template.launch.py')
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(template)),
            launch_arguments={
                'initial_state_file': str(config / 'initial.json'),
                'controller_config': str(config / 'controllers.yaml'),
                'controllers': 'joint_state_broadcaster my_controller',
                'contact_backend': 'analytic',
                'output_dir': str(Path.cwd() / 'results/my_experiment'),
            }.items(),
        ),
    ])
```

## 验证

用生成的 URDF 和世界文件运行模型核查：

```bash
python3 scripts/iac1_tracking_exp020_model_check.py results/iac1_tracking_exp020/model
```

静态核查确认 URDF 转换为 SDF 后保留七个转动关节和直径 **15 mm** 的球面碰撞体。初始球心高度约 **175 mm**，球底到台面间隙 **2.14 mm**，工具杆到台面间隙 **9.19 mm**。软件 EE 的 X/Z 约为 **0.553/0.307 m**，与实机首帧吻合。脚本把转换后的 SDF 和 `model_validation.json` 写入运行目录。

Gazebo 有界面和无界面运行均验证了 `/joint_states` 和两个工具 TF。连续 2 s 仿真时间内，关节角度相对 exp020 首帧的最大差为 $5.89\times10^{-8}$ rad，TF 位置分量与静态核查的最大差为 $2.42\times10^{-8}$ m。接口检查确认七个 effort 命令接口均可用。

模板通过了原生碰撞模式的独立 Gazebo 启动核查。另一个 launch 包含模板，选择解析接触，传入自定义初态 JSON 和控制器 YAML，以新名称激活控制器后完成 12 s。原摩擦入口也完成 12 s 并通过原验收。 [模板包含验证](../../../results/iac1_tracking_020/template_validation/included_analytic/template_inclusion_validation.json)
