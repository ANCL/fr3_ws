# FR3 HFS 笛卡尔混合控制仿真

[English](../gazebo-fr3-hfs-cartesian-hybrid.md) | [简体中文](gazebo-fr3-hfs-cartesian-hybrid.md)

笛卡尔混合控制器使 FR3 软件末端沿基座坐标系的 X 向移动 10 mm，同时沿 −Z 向施加最高 3 N 的压紧力。该工况采用上游 `CartesianHybridController` 的默认五次多项式轨迹和力参考时序。

## 快速开始

在已构建的工作区中启动仿真。控制器完成运行后，Gazebo 窗口保持打开。

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-hybrid-hfs.launch.py gui:=true \
  output_dir:="$PWD/results/gazebo-fr3-hfs-cartesian-hybrid-gui"
```

球头从台面上方开始。控制器先对空载力估计去皮，再逐步压紧并沿 X 向运动，在终点保持后卸载。关闭窗口或按 Ctrl+C 停止 Gazebo。使用 `gui:=false` 可无界面运行。 [启动入口](../../../src/fr3_hmfc/launch/cartesian-hybrid-hfs.launch.py)

## 模型与接触

| 项目 | 实现 |
| --- | --- |
| 软件 | ROS 2 Jazzy、Gazebo Harmonic 8.15.0、Pinocchio 4.1.0 |
| 机器人与工具 | 七关节 FR3、固定指位的 Franka Hand、带 25 mm 球头的刚性工具 |
| 初态 | HFS Run 12 关节姿态，水平台面高约 214 mm，初始预载为零 |
| 物理与控制时序 | 物理步长 50 µs，控制器管理器配置频率为 5 kHz。解析接触每 1 ms 记录一次，控制器遥测约每 20 ms 记录一次，均以仿真时间为准。 |
| 接触 | 当球头压入量 $\delta>0$ 时，沿基座 $+Z$ 施加 $F_n=\max(0,k\delta-cv_z)$。其中 $k=10^6$ N/m、$c=10^3$ N·s/m，摩擦和切向扰动均为零。 |

软件末端位于法兰 +Z 方向约 103 mm 处。球心位置由工具几何决定，与软件末端的运动轨迹有别。压紧力以正值表示。 [HFS 模型](../../models/zh-cn/gazebo-fr3-hfs.md) · [初态](../../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs_initial.json) · [接触配置](../../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs_contact.yaml)

## 控制器与接口

X 向控制结合五次多项式参考加速度、位置和速度反馈，以及 Pinocchio 两关节降阶模型得到的任务惯量与偏置项。X 向积分在到达轨迹终点后开启。默认配置将 Z 向力反馈增益设为零，Z 向采用压紧力前馈。软件末端雅可比矩阵的 X、Z 行将控制力映射到关节 2、4。关节 1、3、5、6、7 以激活时的角度为位置反馈参考。 [混合控制计算](../../../src/fr3_joint_controller/src/cartesian_hybrid_controller.cpp) · [ROS 2 插件](../../../src/fr3_joint_controller/src/cartesian_force_controller.cpp)

| 接口 | 信号 |
| --- | --- |
| `fr3_tcp/force.{x,y,z}` | HFS 硬件后端按动力学残差估算力，并以 5 Hz 滤波。控制器将刚度坐标系下的力转到基座坐标系并去皮。 |
| `/cartesian_hybrid_controller/force_tracking` | `std_msgs/msg/Float64MultiArray`，记录力参考、力估计、X/Z 控制力、软件末端 X/Z 位置、X 向参考与测量速度、阶段码及后端重力补偿前的七轴力矩指令 |
| `/joint_states` | `sensor_msgs/msg/JointState`，记录七轴仿真关节位置、速度和力矩状态 |
| `/clock` 与 `contact.csv` | Gazebo 桥接时钟，以及独立计算的球头法向反力、间隙与速度 |

[HFS 硬件后端](../../../src/fr3_hmfc/src/gazebo-fr3-hfs-hardware.cpp) · [上游控制器说明](../../../src/fr3_joint_controller/CARTESIAN_HYBRID_CONTROL.md)

## 配置、构建与录包

本次运行使用远端 `origin/main` 的 `17bc8b8`，在共享控制器源码与插件清单中保留本地 `b5886a7` 的竖直腕部功能。启动加载的插件是 `fr3_contact_controller/CartesianHybridController`，将上游 YAML 与 HFS 坐标变换合成配置并写入输出目录。X 向运动持续 40 s，终点保持 1 s，加载与卸载各设为 2 s。修改 YAML 后重新启动即可生效。 [上游 YAML](../../../src/fr3_joint_controller/cartesian_hybrid_controller.yaml) · [HFS YAML](../../../src/fr3_hmfc/config/cartesian-hybrid-hfs.yaml) · [运行配置](../../../results/gazebo-fr3-hfs-cartesian-hybrid/fr3_hfs_controllers.yaml) · [本地腕部补丁](../../../results/gazebo-fr3-hfs-cartesian-hybrid/controller-local.patch)

初次构建使用 `./scripts/build.sh`。已有安装目录时，加载仿真环境后重新构建两个相关包。

```bash
colcon build --symlink-install --packages-select fr3_contact_controller fr3_hmfc \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
source scripts/simulation_env.sh
out="$PWD/results/gazebo-fr3-hfs-cartesian-hybrid-repeat"
ros2 launch fr3_hmfc cartesian-hybrid-hfs.launch.py gui:=false \
  auto_activate:=false output_dir:="$out"
```

各终端加载相同的仿真环境，并设置同一个 `out`。先加载控制器并开始录包。

```bash
ros2 run controller_manager spawner cartesian_hybrid_controller --inactive
ros2 bag record --use-sim-time --storage sqlite3 -o "$out/bag" \
  --topics /joint_states /cartesian_hybrid_controller/force_tracking
```

录包订阅两个话题后，从另一终端激活控制器并保存接口列表。

```bash
ros2 control set_controller_state cartesian_hybrid_controller active
ros2 control list_controllers > "$out/list_controllers.txt"
ros2 control list_hardware_interfaces > "$out/list_hardware_interfaces.txt"
```

记录至终止阶段且七轴力矩指令归零，再按 Ctrl+C 依次停止录包和 Gazebo，使日志全部写入。随后在工作区根目录运行分析脚本。 [分析脚本](../../../scripts/gazebo_fr3_hfs_cartesian_hybrid_report.py) · [构建日志](../../../evidence/build-hfs-cartesian-hybrid.log)

```bash
python3 scripts/gazebo_fr3_hfs_cartesian_hybrid_report.py "$out"
```

## 验证与结果

无界面仿真依次经过 `taring`、`force_control`，在激活后 42.9 s 进入 `complete`。控制器成功占用七轴力矩接口，卸载后七轴力矩指令均归零。力控阶段首个样本在 0.263 s，球头在 0.507 s 首次出现正的解析法向反力。

| 检查量 | 实测结果 |
| --- | ---: |
| X 向参考位移与测量位移 | 10.0 mm 和 10.0 mm |
| 力控阶段 X 向位置 RMSE 与最大绝对误差 | 2.01 µm 和 15.7 µm |
| 力控阶段 X 向速度 RMSE | 0.0271 mm/s |
| 采样终点保持段的 X 向平均位置误差 | +2.05 µm |
| 3 N 平台采样时长 | 39.0 s |
| 平台力估计均值与解析反力均值 | 2.98 N 和 2.98 N |
| 平台力估计 RMSE 与解析反力 RMSE | 0.0174 N 和 0.0174 N |
| 解析反力峰值 | 2.98 N |
| 初始球底间隙与最小工具杆间隙 | 0.100 mm 和 12.1 mm |
| 第 2、4 关节力矩指令峰值 | 1.70 N·m 和 1.40 N·m |

在所采样的 3 N 平台内，解析反力持续为正。X 向误差用同一条控制器遥测中的测量值与参考值计算，力误差取各信号的恒定参考区间。绘图按录包仿真时间戳与控制器经过时间的中位偏移，将遥测与 Gazebo 接触和关节数据对齐。终止前剩余偏差最大为 41.0 ms。

## 曲线与数据

![软件末端位置和速度跟踪](../../figures/gazebo-fr3-hfs-cartesian-hybrid/cartesian.png)

![接触力、控制力与球底间隙](../../figures/gazebo-fr3-hfs-cartesian-hybrid/force.png)

![七轴关节位置与速度](../../figures/gazebo-fr3-hfs-cartesian-hybrid/joints.png)

![控制器七轴力矩指令和 Gazebo 关节力矩](../../figures/gazebo-fr3-hfs-cartesian-hybrid/effort.png)

[笛卡尔跟踪 PDF](../../figures/gazebo-fr3-hfs-cartesian-hybrid/cartesian.pdf) · [接触力与控制输入 PDF](../../figures/gazebo-fr3-hfs-cartesian-hybrid/force.pdf) · [关节运动 PDF](../../figures/gazebo-fr3-hfs-cartesian-hybrid/joints.pdf) · [关节力矩 PDF](../../figures/gazebo-fr3-hfs-cartesian-hybrid/effort.pdf)

[ROS 包](../../../results/gazebo-fr3-hfs-cartesian-hybrid/bag/metadata.yaml) · [混合控制遥测](../../../results/gazebo-fr3-hfs-cartesian-hybrid/hybrid_tracking.csv) · [关节状态](../../../results/gazebo-fr3-hfs-cartesian-hybrid/joint_states.csv) · [解析接触](../../../results/gazebo-fr3-hfs-cartesian-hybrid/contact.csv) · [验收指标](../../../results/gazebo-fr3-hfs-cartesian-hybrid/validation.json) · [启动日志](../../../results/gazebo-fr3-hfs-cartesian-hybrid/launch.log)
