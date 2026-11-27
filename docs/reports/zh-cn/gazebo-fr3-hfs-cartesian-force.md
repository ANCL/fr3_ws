# gazebo-fr3-hfs 笛卡尔力控制仿真

[English](../gazebo-fr3-hfs-cartesian-force.md) | [简体中文](gazebo-fr3-hfs-cartesian-force.md)

ROS 2 笛卡尔力控制器在 HFS 场景中触碰台面并进入调力阶段。在原始运行中，首次碰撞后球头弹离台面，估计力降到 0.5 N 以下，控制器在 0.576 s 触发接触丢失保护，七轴力矩指令随后降为零。这次试验覆盖了接近、碰撞和接触丢失终止，2 N 保持和计划卸载阶段位于终止点之后。

## 快速开始

在已构建的工作区内运行。Gazebo 自动开始实验，控制器进入终止阶段后窗口仍保持打开。关闭 Gazebo 或按 Ctrl+C 结束仿真。

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-force-hfs.launch.py gui:=true \
  output_dir:="$PWD/results/gazebo-fr3-hfs-cartesian-force-gui"
```

[启动文件](../../../src/fr3_hmfc/launch/cartesian-force-hfs.launch.py) · [控制器配置](../../../src/fr3_hmfc/config/cartesian-force-hfs.yaml)

## 模型与接触

| 项目 | 仿真设置 |
| --- | --- |
| 运行环境 | ROS 2 Jazzy、Gazebo Harmonic 8.15.0 和 Pinocchio 4.1.0。 |
| 机械臂与工具 | 七轴 FR3、手指固定的官方 Franka Hand、直径 25 mm 的刚性球头。软件末端点和球心分别位于法兰 +Z 方向约 103 mm 和 179 mm 处。 |
| 台面与初态 | 世界坐标系下台面水平，高度 217 mm。初始球底间隙约 2.05 mm，初始预载为零。 |
| 接触力 | 当压入深度 $\delta>0$ 时，Gazebo 沿竖直向上通过球心施加法向反力 $F_n=\max(0,k\delta-cv_z)$。刚度为 $10^6$ N/m，阻尼为 $10^3$ N·s/m。切向扰动和摩擦系数均为零。 |
| 时间设置 | 物理步长为 50 µs，控制器管理器配置为 1 kHz，接触 CSV 约以 1 kHz 记录，实测控制器遥测间隔中位数为 20 ms。 |

[HFS 模型与初态](../../models/zh-cn/gazebo-fr3-hfs.md) · [解析接触配置](../../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs_contact.yaml) · [接触系统](../../../src/fr3_hmfc/src/cartesian-fic1-sphere-contact.cpp)

## 接口与控制

仿真加载 `contact-control-franka-ros2` 子模块的 `fr3_joint_controller/CartesianForceController`。控制器先用 250 ms 去皮，再启动 6 s 参考力序列，分别用 2 s 平滑上升、2 s 保持在 2 N 和 2 s 平滑卸载。估计力连续 30 ms 达到 0.5 N 才确认接触。压紧指令由参考力前馈和 PI 组成，比例与积分增益分别为 0.2 和 0.5，积分在确认接触后启用。第 2、4 轴通过末端 Z 向雅可比施加压紧力矩，其余五轴用关节 PD 保持采集到的起始角度。 [控制器源码](../../../src/fr3_joint_controller/src/cartesian_force_control.cpp)

HFS 启动入口选择 `fr3_hmfc/HfsHardware`。该插件在动力学与重力补偿中计入固定工具总成，并通过 5 Hz 滤波的动力学残差估计外力。导出的 `fr3_tcp` 接口按 Franka 约定，在刚度坐标系下表达机器人对环境的力。控制器将力转换到基座系、对 Z 分量取反，再减去零点偏置，得到正的压紧力估计 $\hat F$。接触模块独立记录施加于球头的解析反力 $F_n$，可与滤波后的力估计对照。 [HFS 仿真硬件后端](../../../src/fr3_hmfc/src/gazebo-fr3-hfs-hardware.cpp)

| 信号 | 数据 |
| --- | --- |
| `fr3_joint1` 至 `fr3_joint7` | 位置和速度状态，以及七路占用的力矩指令接口。 |
| `fr3_tcp/force.x`、`force.y`、`force.z` | 刚度坐标系下的三轴力估计。 |
| `/cartesian_force_controller/force_tracking` | 阶段、参考力、估计力、压紧指令、末端 X 和 Z 以及重力补偿前的七轴力矩指令 $u_i$。 |
| `/joint_states` | 七轴关节位置、速度及 Gazebo 在关节轴上投影的力矩状态 $\tau_i$。 |
| `/clock`、`contact.csv` | 仿真时钟、球心位置和速度，以及解析接触力和各记录间隔内的峰值。 |

## 构建与录制

首次运行前，用 `git submodule update --init --recursive` 初始化子模块，使用 `./scripts/build.sh` 构建。启动文件用同一份 HFS 初态生成机械臂的起始姿态和控制器激活检查参数，并将解析后的 ROS 参数和模型文件写入输出目录。修改配置后重新启动即可生效。每次录制使用新的输出目录。

在第一个终端启动无界面仿真。

```bash
source scripts/simulation_env.sh
out="$PWD/results/gazebo-fr3-hfs-cartesian-force-repeat"
ros2 launch fr3_hmfc cartesian-force-hfs.launch.py gui:=false auto_activate:=false output_dir:="$out"
```

在第二个终端加载控制器并保持未激活，随后启动录包。等录包器订阅到两个话题。

```bash
source scripts/simulation_env.sh
out="$PWD/results/gazebo-fr3-hfs-cartesian-force-repeat"
ros2 run controller_manager spawner cartesian_force_controller --inactive
ros2 bag record --use-sim-time --storage sqlite3 -o "$out/bag" \
  --topics /joint_states /cartesian_force_controller/force_tracking
```

在第三个终端激活控制器。终止且力矩降为零后，再记录至少 0.4 s 仿真时间。先停止录包，再关闭 Gazebo 以写完接触 CSV，最后执行分析脚本。

```bash
source scripts/simulation_env.sh
out="$PWD/results/gazebo-fr3-hfs-cartesian-force-repeat"
ros2 control set_controller_state cartesian_force_controller active
# 终止且力矩归零后，在关闭 Gazebo 前执行
ros2 control list_controllers > "$out/list_controllers.txt"
ros2 control list_hardware_interfaces > "$out/list_hardware_interfaces.txt"
# 停止录包和 Gazebo 后执行
python3 scripts/gazebo_fr3_hfs_cartesian_force_report.py "$out"
```

[分析与绘图脚本](../../../scripts/gazebo_fr3_hfs_cartesian_force_report.py)

## 验证与结果

通过 `cartesian-force-hfs.launch.py` 复测，生成的 URDF 加载了 `fr3_hmfc/HfsHardware`。去皮阶段估计力接近零，接触后读到正压紧力。首次接触发生在 0.518 s，解析反力峰值为 25.1 N，控制器在 0.578 s 触发 `contact_lost`，七轴力矩指令最终归零。下文图表展示原始运行。 [复测验证数据](../../../results/gazebo-fr3-hfs-cartesian-force-hfs-hardware/validation.json) · [复测力曲线](../../../results/gazebo-fr3-hfs-cartesian-force-hfs-hardware/figures/force.pdf)

控制器管理器报告插件处于激活状态，七路力矩接口已占用，三路 TCP 力状态接口可用。修正 TCP 力符号前，球头已触碰台面，但控制器在 4 s 触发 `no_contact`。终止时控制器的力估计为 −2.86 N，同一时刻采样的解析反力为 +0.855 N。修正后，阶段依次为去皮、寻找接触、调力、接触丢失。 [修正前](../../../results/gazebo-fr3-hfs-cartesian-force-trial/validation.json) · [修正后](../../../results/gazebo-fr3-hfs-cartesian-force/validation.json)

| 修正 TCP 力符号后的测量项 | 结果 |
| --- | ---: |
| 终止前首次和最后一次出现非零反力的记录间隔 | 0.518 s 和 0.523 s |
| 首次记录到调力阶段的时刻 | 0.552 s |
| 终止时刻 | 0.576 s |
| 终止时的估计力和解析反力 | 0.494 N 和 0 N |
| 解析接触反力峰值 | 23.7 N |
| 球头最大压入深度 | 20.6 µm |
| 终止前球心最大向下速度 | 15.8 mm/s |
| 第 2、4 轴力矩指令绝对值峰值 | 0.216 N·m 和 0.182 N·m |
| 终止前第 7 轴速度绝对值峰值 | 1.38 rad/s |
| 最终控制器力矩指令 | 七轴均为 0 N·m |

以上时间以去皮结束为零点。控制器遥测没有消息头，分析脚本用包内仿真时间和遥测中的实验计时字段对齐。接近与调力阶段的对齐残差最大为 0.300 ms。控制器的力上限作用于滤波后的估计力，23.7 N 来自接触日志中的首次碰撞峰值。球头弹离台面后，估计力才完成 30 ms 接触确认，这与估计器的滤波滞后相符。终止后控制器力矩降为零，第 7 轴在解析接触场景中仍继续漂移。

对照运行将接触丢失阈值降至 0.1 N。球头在首次碰撞后约 0.524 s 弹离台面，保护推迟到 0.633 s 触发，终止阶段仍为 `contact_lost`，七轴力矩指令最终归零。两组的接触确认阈值均为 0.5 N。 [对照参数](../../../results/gazebo-fr3-hfs-cartesian-force-threshold-repeat/threshold_override.yaml) · [对照结果](../../../results/gazebo-fr3-hfs-cartesian-force-threshold-repeat/validation.json)

一键入口通过了有界面启动检查，Gazebo 窗口打开，两项控制器自动激活并开始发布力控遥测。 [GUI 启动日志](../../../results/gazebo-fr3-hfs-cartesian-force-gui-smoke/launch.log)

[验证 JSON](../../../results/gazebo-fr3-hfs-cartesian-force/validation.json) · [ROS 包](../../../results/gazebo-fr3-hfs-cartesian-force/bag/metadata.yaml) · [力控遥测](../../../results/gazebo-fr3-hfs-cartesian-force/force_tracking.csv) · [关节状态](../../../results/gazebo-fr3-hfs-cartesian-force/joint_states.csv) · [解析接触 CSV](../../../results/gazebo-fr3-hfs-cartesian-force/contact.csv) · [启动日志](../../../results/gazebo-fr3-hfs-cartesian-force/launch.log)

## 结果图

力曲线展示参考力、实时估计力、各日志间隔中的解析反力峰值、压紧指令和球底间隙 $g$。估计力曲线截取自持续更新的阶段。 [PDF](../../figures/gazebo-fr3-hfs-cartesian-force/force.pdf)

![力反馈、压紧指令和球底间隙](../../figures/gazebo-fr3-hfs-cartesian-force/force.png)

关节位置以去皮结束时的采样值为零点。零线对应五个 PD 保持关节的近似位置参考和零速度参考。关节 2、4 用于力控制。第三幅子图展示球心竖直速度。 [PDF](../../figures/gazebo-fr3-hfs-cartesian-force/motion.pdf)

![关节位置、关节速度及球心竖直速度](../../figures/gazebo-fr3-hfs-cartesian-force/motion.png)

上图为重力补偿前的七轴力矩指令，下图为 Gazebo 的关节力矩状态。 [PDF](../../figures/gazebo-fr3-hfs-cartesian-force/effort.pdf)

![控制器力矩指令和 Gazebo 关节力矩](../../figures/gazebo-fr3-hfs-cartesian-force/effort.png)
