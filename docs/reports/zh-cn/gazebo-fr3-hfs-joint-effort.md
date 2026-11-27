# gazebo-fr3-hfs 关节力矩控制仿真

[English](../gazebo-fr3-hfs-joint-effort.md) | [简体中文](gazebo-fr3-hfs-joint-effort.md)

本报告的无界面试验使用原 HFS 几何，球头直径 15 mm，台面高度 165 mm。激活 `JointEffortController` 后记录了 8.62 s 仿真运动。第 2 关节的参考行程为 2°，实际最大位移为 1.23°。球头在往返过程中接触台面，法向反力峰值为 10.3 N。[当前 HFS 场景](../../models/zh-cn/gazebo-fr3-hfs.md)

## 快速开始

从已构建的工作空间根目录执行下列命令，在当前安装的 HFS 场景中运行关节力矩控制器。参考轨迹在 6 s 仿真时间后回到起点，Gazebo 窗口保持打开，控制器继续保持激活时的姿态。

```bash
source scripts/simulation_env.sh
out="$PWD/results/gazebo-fr3-hfs-joint-effort-gui"
ros2 launch fr3_hmfc gazebo-fr3-hfs.launch.py gui:=true contact_backend:=analytic \
  controller_config:="$PWD/src/fr3_hmfc/config/gazebo-fr3-hfs/joint_effort_controller.yaml" \
  controllers:="joint_state_broadcaster joint_effort_controller" output_dir:="$out"
```

[HFS 场景](../../models/zh-cn/gazebo-fr3-hfs.md) · [控制器配置](../../../src/fr3_hmfc/config/gazebo-fr3-hfs/joint_effort_controller.yaml)

## 仿真模型与接触

运行环境为 ROS 2 Jazzy、Gazebo Harmonic 8.15.0 和 Pinocchio 4.1.0。沿用 HFS 的七转动关节 FR3、半径为 7.5 mm 的固定球头和世界坐标系中 $z=165$ mm 的水平台面。球头初始间隙为 2.14 mm，初始预载为零。运行使用场景的解析接触选项，摩擦系数和切向扰动均取零。[HFS 模型与初态](../../../src/fr3_hmfc/config/gazebo-fr3-hfs/) · [接触参数](../../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs_contact.yaml)

接触系统根据球头最低点计算压入量。有压入时，沿世界坐标系 $+Z$ 方向施加 $F_n=\max(0,k\delta-cv_z)$，其中 $\delta$ 为压入量，$v_z$ 为球心竖直速度。Gazebo 硬件接口根据包含固定工具组件的 URDF 计算重力补偿，并加到关节力矩指令上。[接触系统](../../../src/fr3_hmfc/src/cartesian-fic1-sphere-contact.cpp) · [Gazebo 重力补偿](../../../src/franka_ros2/franka_gazebo/franka_gazebo_hardware/src/franka_gazebo_hardware_interface.cpp)

## 接口与控制

控制器读取七个关节的位置与速度，占用七个力矩命令接口，并在激活时记录当前关节位置。前 6 s 内，第 2 关节跟踪 $q_{2,d}(t)=q_{2,0}+A\sin^4(\pi t/6)$，其中 $A=2^\circ$。第 2 关节将参考加速度与位置、速度误差反馈相加，反馈增益分别为 10 和 2。其加速度指令通过 Pinocchio 逆动力学换算为力矩，控制器内的动力学模型将重力设为零。其余六轴使用增益为 10 和 2 的反馈保持激活位置。[控制器源码](../../../src/fr3_joint_controller/src/joint_effort_controller.cpp)

| 信号 | 用途 |
| --- | --- |
| `/joint_effort_controller/joint2_tracking` | 第 2 关节参考位置、实测位置和速度、误差、更新周期和重力补偿前的控制指令 $u_2$。绘图脚本根据发布的位置参考与轨迹公式重建参考速度。 |
| `/joint_states` | 七轴关节位置、速度和 Gazebo 力矩状态 $\tau_i$。力矩状态来自关节传递力矩在关节轴方向的投影，包含后端重力补偿和负载的影响。 |
| `/clock` 与 `contact.csv` | 仿真时钟与解析接触反力。每条接触数据保留瞬时值，以及约 1 ms 记录间隔内的反力极值。 |

## 构建与记录

首次运行前执行 `git submodule update --init --recursive` 和 `./scripts/build.sh`。启动入口沿用 HFS 模型，通过独立 YAML 注册控制器，更新率为 1 kHz。物理步长为 50 µs。本次控制器更新周期中位数为 1 ms，第 2 关节遥测间隔中位数为 20 ms。轨迹幅值和时长由控制器源码定义，修改后需重新编译 `fr3_joint_controller`。

记录新试验时，选择新的输出目录，并在启动 Gazebo **之前**打开记录器。两个终端使用相同的 `out`。将启动命令中的 `gui:=true` 改为 `gui:=false` 可无界面运行。

```bash
source scripts/simulation_env.sh
out="$PWD/results/gazebo-fr3-hfs-joint-effort-repeat"
mkdir -p "$out"
ros2 bag record -s sqlite3 -o "$out/bag" \
  --topics /joint_states /joint_effort_controller/joint2_tracking /clock
```

录包时，将启动命令中的控制器设为 `controllers:=joint_state_broadcaster`。配置关节力矩控制器后，等录包终端显示已订阅 `/joint_effort_controller/joint2_tracking`，再执行激活命令。

```bash
ros2 run controller_manager spawner joint_effort_controller --inactive
ros2 control set_controller_state joint_effort_controller active
ros2 control list_controllers > "$out/list_controllers.txt"
ros2 control list_hardware_interfaces > "$out/list_hardware_interfaces.txt"
```

记录至少 8 s 的仿真遥测后，停止录包并关闭 Gazebo 以写完接触日志，再在已加载环境的终端运行报告脚本。

```bash
python3 scripts/gazebo_fr3_hfs_joint_effort_report.py "$out"
```

[验证与绘图脚本](../../../scripts/gazebo_fr3_hfs_joint_effort_report.py)

## 验证与结果

控制器进入 `active` 状态并占用七个关节的力矩接口。所记录的参考轨迹在 3 s 达到 2° 峰值，并在 6 s 后返回初始位置。分析窗口内有 431 条控制器遥测、8,621 条七轴关节状态和 8,620 条接触数据。采样得到的第 2 关节力矩指令幅值低于 2 N·m 限幅。

| 指标 | 结果 |
| --- | ---: |
| 第 2 关节实际最大位移 | 1.23° |
| 第 2 关节 6 s 运动段位置 RMSE | 0.375° |
| 第 2 关节最大绝对位置误差 | 0.770° |
| 第 2 关节 6 s 运动段速度 RMSE | 0.379°/s |
| 第 2 关节 7 s 后位置 RMSE | 0.0114° |
| 第 2 关节控制指令 $u_2$ 的最大绝对值 | 0.222 N·m |
| 第 2 关节 Gazebo 力矩状态 $\tau_2$ 的最大绝对值 | 31.2 N·m |
| 第 4 关节相对场景初态的最大位移 | 1.15° |
| 首次与末次产生非零法向反力的记录时刻 | 1.29 s 与 4.79 s |
| 法向反力峰值与末值 | 10.3 N 与 0 N |
| 工具杆距台面的最小间隙 | 7.03 mm |

初次接触时第 2 关节速度出现下降，接触时段覆盖 3 s 的参考峰值。法向反力来自仿真接触模型。本关节控制器的控制律未使用力参考或力反馈。

[验证数据](../../../results/gazebo-fr3-hfs-joint-effort/validation.json) · [控制器状态](../../../results/gazebo-fr3-hfs-joint-effort/list_controllers.txt) · [力矩接口占用](../../../results/gazebo-fr3-hfs-joint-effort/list_hardware_interfaces.txt) · [启动日志](../../../results/gazebo-fr3-hfs-joint-effort/launch.log)

[ROS 包元数据](../../../results/gazebo-fr3-hfs-joint-effort/bag/metadata.yaml) · [第 2 关节遥测 CSV](../../../results/gazebo-fr3-hfs-joint-effort/joint2_tracking.csv) · [七轴关节状态 CSV](../../../results/gazebo-fr3-hfs-joint-effort/joint_states.csv) · [接触 CSV](../../../results/gazebo-fr3-hfs-joint-effort/contact.csv)

### 结果曲线

第 2 关节位置跟踪、速度跟踪及重力补偿前的控制输入。[PDF](../../figures/gazebo-fr3-hfs-joint-effort/joint2_tracking.pdf)

![第 2 关节跟踪与控制输入](../../figures/gazebo-fr3-hfs-joint-effort/joint2_tracking.png)

七轴关节位置变化、速度及 Gazebo 力矩状态。第 2 关节位置以激活位置为基准，其余六轴以场景初态为基准。[PDF](../../figures/gazebo-fr3-hfs-joint-effort/joint_responses.pdf)

![七轴关节位置、速度与力矩](../../figures/gazebo-fr3-hfs-joint-effort/joint_responses.png)

记录间隔内的法向反力最大值和球头与台面之间的有符号间隙。负间隙对应解析模型的压入。[PDF](../../figures/gazebo-fr3-hfs-joint-effort/sphere_contact.pdf)

![球头法向反力与台面间隙](../../figures/gazebo-fr3-hfs-joint-effort/sphere_contact.png)
