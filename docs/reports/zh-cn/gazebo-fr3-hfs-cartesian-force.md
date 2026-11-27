# gazebo-fr3-hfs 笛卡尔力控制仿真

[English](../gazebo-fr3-hfs-cartesian-force.md) | [简体中文](gazebo-fr3-hfs-cartesian-force.md)

初始球底间隙缩小到 0.100 mm 后，5 kHz HFS 工况三次运行中有两次连续保持 2 N 达 2 s，并完成卸载。采用原接触参数，两次首次碰撞的峰值为 2.94–2.95 N。球头短暂回弹，最大再分离间隙为 18.1 µm，随后恢复连续接触。另一次在仿真启动时提前接触，随后触发力超限。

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
| 台面与初态 | 世界坐标系下台面水平，高度约 219 mm。当前初始球底间隙为 0.100 mm，预载为零。此前工况的间隙为 0.200 mm 和 2.05 mm。 |
| 接触力 | 当压入深度 $\delta>0$ 时，Gazebo 沿竖直向上通过球心施加法向反力 $F_n=\max(0,k\delta-cv_z)$。刚度为 $10^6$ N/m，阻尼为 $10^3$ N·s/m。切向扰动和摩擦系数均为零。 |
| 时间设置 | 物理步长为 50 µs，控制器管理器现为 5 kHz（此前基线为 1 kHz），接触 CSV 约以 1 kHz 记录，实测控制器遥测间隔中位数为 20 ms。 |

[HFS 模型与初态](../../models/zh-cn/gazebo-fr3-hfs.md) · [解析接触配置](../../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs_contact.yaml) · [接触系统](../../../src/fr3_hmfc/src/cartesian-fic1-sphere-contact.cpp)

## 接口与控制

仿真加载 `contact-control-franka-ros2` 在 `ff2153e` 的 `fr3_joint_controller/CartesianForceController`。激活时采集七轴角度，去皮期间由关节 PD 保持，要求在 2 s 内取得连续 250 ms 的静止样本。随后进入 `force_control`，第 2、4 轴从最后一次保持力矩平滑过渡到力控力矩，过渡时间为 150 ms。其余五轴继续保持激活时的角度。估计力连续 30 ms 达到 0.5 N 后确认接触，积分在接触确认且过渡结束后启用。HFS 沿用 2 N 目标、各 2 s 的上升、保持和卸载段，比例与积分增益分别为 0.2 和 0.5，末端竖直速度保护阈值为 20 mm/s。HFS 配置显式提供两组工具变换。 [控制器源码](../../../src/fr3_joint_controller/src/cartesian_force_control.cpp) · [HFS 工况参数](../../../src/fr3_hmfc/config/cartesian-force-hfs.yaml)

HFS 启动入口选择 `fr3_hmfc/HfsHardware`。该插件在动力学与重力补偿中计入固定工具总成，并通过 5 Hz 滤波的动力学残差估计外力。导出的 `fr3_tcp` 接口按 Franka 约定，在刚度坐标系下表达机器人对环境的力。控制器将力转换到基座系、对 Z 分量取反，再减去零点偏置，得到正的压紧力估计 $\hat F$。接触模块独立记录施加于球头的解析反力 $F_n$，可与滤波后的力估计对照。 [HFS 仿真硬件后端](../../../src/fr3_hmfc/src/gazebo-fr3-hfs-hardware.cpp)

| 信号 | 数据 |
| --- | --- |
| `fr3_joint1` 至 `fr3_joint7` | 位置和速度状态，以及七路占用的力矩指令接口。 |
| `fr3_tcp/force.x`、`force.y`、`force.z` | 刚度坐标系下的三轴力估计。 |
| `/cartesian_force_controller/force_tracking` | 阶段、参考力、估计力、压紧指令、末端 X 和 Z、重力补偿前的七轴力矩指令 $u_i$、末端 Z 向速度及其保护阈值。 |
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

### 当前 0.100 mm 间隙的 5 kHz 验证

台面再抬高 0.100 mm。本次仿真使用 `HfsHardware`，起始姿态、控制器参数、接触刚度和阻尼均与 0.200 mm 工况相同。几何检查确认初始间隙为 0.100 mm，去皮期间记录的法向反力始终为零。 [台面配置](../../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs.world.sdf) · [几何检查](../../../results/gazebo-fr3-hfs-gap-100um-model-check/model_validation.json)

| 指标 | 0.100 mm 间隙 | 0.200 mm 基线 |
| --- | ---: | ---: |
| 首次碰撞峰值 | 2.94–2.95 N | 4.83 N |
| 首次接触后至卸载前的最大再分离间隙 | 18.1 µm | 38.8 µm |
| 完整 2 s 保持段的解析反力最大误差 | 3.82 mN | 3.86 mN |

两次完成的运行均在激活后 2.25–4.25 s 保持 2 N。每轮的 2,001 个接触记录区间内，解析反力始终为正，且处于 2.0 ± 0.2 N 范围。每轮 99 个力估计样本也均在该范围内。控制器进入计划卸载，在 5.62 s 进入 `complete`，七轴力矩指令随后归零。 [首轮保持验证](../../../results/gazebo-fr3-hfs-cartesian-force-gap-100um/hold_validation.json) · [确认轮保持验证](../../../results/gazebo-fr3-hfs-cartesian-force-gap-100um-confirmation/hold_validation.json) · [首轮回弹指标](../../../results/gazebo-fr3-hfs-cartesian-force-gap-100um/rebound_validation.json) · [确认轮回弹指标](../../../results/gazebo-fr3-hfs-cartesian-force-gap-100um-confirmation/rebound_validation.json) · [0.200 mm 回弹指标](../../../results/gazebo-fr3-hfs-cartesian-force-close-gap/rebound_validation.json)

其中一次复测在仿真开始后的 5.20 ms 内就发生了接触，早于控制器激活。激活前的解析反力为 75.7 N，控制器在第一次更新时进入 `force_limit`，去皮尚未开始。这一轮单独记录为启动异常。 [启动指标](../../../results/gazebo-fr3-hfs-cartesian-force-gap-100um-repeat/startup_validation.json) · [启动 ROS 包](../../../results/gazebo-fr3-hfs-cartesian-force-gap-100um-repeat/bag/metadata.yaml)

![初始间隙为 0.100 mm 时 HFS 的力跟踪和球底间隙](../../figures/gazebo-fr3-hfs-cartesian-force/gap-100um-force.png)

[力和间隙 PDF](../../figures/gazebo-fr3-hfs-cartesian-force/gap-100um-force.pdf) · [关节运动](../../../results/gazebo-fr3-hfs-cartesian-force-gap-100um/figures/motion.pdf) · [关节力矩](../../../results/gazebo-fr3-hfs-cartesian-force-gap-100um/figures/effort.pdf) · [ROS 包](../../../results/gazebo-fr3-hfs-cartesian-force-gap-100um/bag/metadata.yaml) · [解析接触](../../../results/gazebo-fr3-hfs-cartesian-force-gap-100um/contact.csv)

### 此前 0.200 mm 间隙的 5 kHz 复测

相对此前的大间隙工况，台面抬高了 1.85 mm。两次的控制器 YAML 与此前 5 kHz 记录一致，接触配置中只有平面高度改变。两次均使用原刚度、阻尼、零初始预载及力控保护阈值。原生模型检查核实了初始间隙，解析接触日志记录到去皮期间法向力为零。 [台面配置](../../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs.world.sdf) · [几何检查](../../../results/gazebo-fr3-hfs-close-gap-model-check/model_validation.json)

| 测量项 | 首轮 | 复测 |
| --- | ---: | ---: |
| 初始球底间隙 | 0.200 mm | 0.200 mm |
| 碰撞前球心最大下行速度 | 2.85 mm/s | 2.85 mm/s |
| 全程解析反力峰值 | 4.83 N | 4.83 N |
| 2 N 保持段，激活后计时 | 2.25–4.25 s | 2.25–4.25 s |
| 估计力保持段均方根误差 | 2.17 mN | 2.17 mN |
| 解析反力保持段均方根误差 | 2.22 mN | 2.22 mN |
| 解析反力保持段最大偏差 | 3.85 mN | 3.86 mN |
| 终止状态 | 5.62 s，`complete` | 5.62 s，`complete` |

用已知的三次卸载参考曲线和控制器计时反推保持段边界。每次保持段有 99 个力估计样本，解析反力的 2,001 个记录区间覆盖完整的 2 s。所记录的两种力均处于 2.0 ± 0.2 N 内，且解析反力始终为正。两次均进入计划卸载、以 `complete` 结束，七轴力矩指令最终归零。原刚度的两次运行均通过验收。 [首轮保持验证](../../../results/gazebo-fr3-hfs-cartesian-force-close-gap/hold_validation.json) · [第二轮保持验证](../../../results/gazebo-fr3-hfs-cartesian-force-close-gap-repeat/hold_validation.json)

首次接触后仍有短暂回弹，球头随后重新触碰台面并持续接触至保持段结束。力曲线展示了去皮、接触、完整保持段和卸载。 [PDF](../../figures/gazebo-fr3-hfs-cartesian-force/close-gap-force.pdf)

![HFS 小间隙工况力跟踪和球底间隙](../../figures/gazebo-fr3-hfs-cartesian-force/close-gap-force.png)

| 工况 | 录包与数据 | 结果图 |
| --- | --- | --- |
| 首轮 | [ROS 包](../../../results/gazebo-fr3-hfs-cartesian-force-close-gap/bag/metadata.yaml) · [力控遥测](../../../results/gazebo-fr3-hfs-cartesian-force-close-gap/force_tracking.csv) · [关节状态](../../../results/gazebo-fr3-hfs-cartesian-force-close-gap/joint_states.csv) · [解析接触](../../../results/gazebo-fr3-hfs-cartesian-force-close-gap/contact.csv) | [关节运动](../../../results/gazebo-fr3-hfs-cartesian-force-close-gap/figures/motion.pdf) · [关节力矩](../../../results/gazebo-fr3-hfs-cartesian-force-close-gap/figures/effort.pdf) |
| 复测 | [ROS 包](../../../results/gazebo-fr3-hfs-cartesian-force-close-gap-repeat/bag/metadata.yaml) · [力控遥测](../../../results/gazebo-fr3-hfs-cartesian-force-close-gap-repeat/force_tracking.csv) · [关节状态](../../../results/gazebo-fr3-hfs-cartesian-force-close-gap-repeat/joint_states.csv) · [解析接触](../../../results/gazebo-fr3-hfs-cartesian-force-close-gap-repeat/contact.csv) | [力和间隙](../../../results/gazebo-fr3-hfs-cartesian-force-close-gap-repeat/figures/force.pdf) · [关节运动](../../../results/gazebo-fr3-hfs-cartesian-force-close-gap-repeat/figures/motion.pdf) · [关节力矩](../../../results/gazebo-fr3-hfs-cartesian-force-close-gap-repeat/figures/effort.pdf) |

### 此前 2.05 mm 间隙的 5 kHz 复测

两组均使用 `HfsHardware`、50 µs 物理步长及原有 2 N 力控参数和去皮判据。第一组沿用原接触刚度，第二组通过临时[对照启动入口](../../../results/gazebo-fr3-hfs-cartesian-force-5khz-soft/comparison.launch.py)降低刚度。两组生成的控制器 YAML 完全一致，接触阻尼均为 $10^3\,\mathrm{N\,s/m}$。小间隙配置延续 5 kHz 和原接触刚度。

| 测量项 | 原刚度组 | 降刚度组 |
| --- | ---: | ---: |
| 解析接触刚度 | $10^6$ N/m | $10^5$ N/m |
| 关节状态时间戳间隔中位数 | 0.200 ms | 0.200 ms |
| 去皮阶段第 7 轴速度绝对值峰值 | $2.37\times10^{-10}$ rad/s | $2.37\times10^{-10}$ rad/s |
| 激活后首次记录到力控阶段 | 0.262 s | 0.262 s |
| 首次至末次出现非零解析反力的时刻 | 0.770–0.776 s | 0.770–0.785 s |
| 解析反力峰值 | 25.2 N | 15.5 N |
| 终止原因与控制器计时 | `contact_lost`，0.830 s | `contact_lost`，0.829 s |
| 进入 2 N 保持段的时长 | 0 s | 0 s |

5 kHz 下两组都完成了连续静止采样。降刚度使反力峰值降低 38.6%，并延长首次接触。两组随后均出现球头离台，力估计降到 0.5 N 以下，七轴力矩指令最终归零。两组遥测中的最大参考力均为 0.404 N。去皮和终止时刻以控制器内部计时为准。原刚度组在去皮初段的录包接收时间戳对齐后最多滞后 183 ms，启动细节应以控制器计时和关节状态时间戳为准。 [原刚度验证](../../../results/gazebo-fr3-hfs-cartesian-force-5khz/validation.json) · [降刚度验证](../../../results/gazebo-fr3-hfs-cartesian-force-5khz-soft/validation.json)

| 工况 | 原始数据 | 结果图 |
| --- | --- | --- |
| 原刚度 | [ROS 包](../../../results/gazebo-fr3-hfs-cartesian-force-5khz/bag/metadata.yaml) · [力控遥测](../../../results/gazebo-fr3-hfs-cartesian-force-5khz/force_tracking.csv) · [关节状态](../../../results/gazebo-fr3-hfs-cartesian-force-5khz/joint_states.csv) · [接触反力](../../../results/gazebo-fr3-hfs-cartesian-force-5khz/contact.csv) | [力和间隙](../../../results/gazebo-fr3-hfs-cartesian-force-5khz/figures/force.pdf) · [关节运动](../../../results/gazebo-fr3-hfs-cartesian-force-5khz/figures/motion.pdf) · [关节力矩](../../../results/gazebo-fr3-hfs-cartesian-force-5khz/figures/effort.pdf) |
| 降刚度 | [ROS 包](../../../results/gazebo-fr3-hfs-cartesian-force-5khz-soft/bag/metadata.yaml) · [力控遥测](../../../results/gazebo-fr3-hfs-cartesian-force-5khz-soft/force_tracking.csv) · [关节状态](../../../results/gazebo-fr3-hfs-cartesian-force-5khz-soft/joint_states.csv) · [接触反力](../../../results/gazebo-fr3-hfs-cartesian-force-5khz-soft/contact.csv) | [力和间隙](../../../results/gazebo-fr3-hfs-cartesian-force-5khz-soft/figures/force.pdf) · [关节运动](../../../results/gazebo-fr3-hfs-cartesian-force-5khz-soft/figures/motion.pdf) · [关节力矩](../../../results/gazebo-fr3-hfs-cartesian-force-5khz-soft/figures/effort.pdf) |

### 此前的 1 kHz 基线

两组均通过正式 HFS 入口加载 `fr3_hmfc/HfsHardware`，并占用七路力矩指令接口。阶段均为 `taring → tare_timeout`（阶段码 0 和 14），去皮期间解析法向力始终为零。新版结果的时间以控制器激活为零点。

| 测量项 | 第一次 | 第二次 |
| --- | ---: | ---: |
| 终止时刻 | 2.00 s | 2.00 s |
| 由关节采样重建的最长连续静止区间 | 14.0 ms | 14.0 ms |
| 终止前第 7 轴速度绝对值峰值 | 4.20 rad/s | 3.15 rad/s |
| 终止前第 7 轴角度偏差绝对值峰值 | 2.62° | 1.49° |
| 控制器遥测的末端 Z 向速度绝对值峰值 | 3.64 mm/s | 2.79 mm/s |
| 终止前球头最小间隙 | 2.01 mm | 2.02 mm |
| 终止前解析接触反力峰值 | 0 N | 0 N |
| 七轴最终力矩指令 | 0 N·m | 0 N·m |

任一关节速度超过 0.02 rad/s，或偏离激活角度超过 0.02 rad，控制器都会重新开始累积静止样本。根据关节状态重建，两组最长连续静止区间都只有 14.0 ms，低于所需的 250 ms，越限主要集中在第 7 轴。两组末端 Z 向速度均低于另设的 20 mm/s 阈值。实验在过渡到力控和启动 2 N 参考力曲线前结束。 [去皮判据源码](../../../src/fr3_joint_controller/src/cartesian_force_control.cpp) · [第一次验证数据](../../../results/gazebo-fr3-hfs-cartesian-force-ff2153e/validation.json) · [第二次验证数据](../../../results/gazebo-fr3-hfs-cartesian-force-ff2153e-repeat/validation.json)

上一版 `85b3147` 与 `HfsHardware` 配合时，去皮阶段的关节 PD 力矩为零。该版在去皮结束后 0.518 s 触碰台面，碰撞力峰值 25.1 N，并在去皮结束后 0.578 s 触发 `contact_lost`。两个版本均在进入 2 N 保持阶段前结束。 [上一版 HfsHardware 复测](../../../results/gazebo-fr3-hfs-cartesian-force-hfs-hardware/validation.json) · [早期力符号检查](../../../results/gazebo-fr3-hfs-cartesian-force-trial/validation.json) · [早期失联阈值对照](../../../results/gazebo-fr3-hfs-cartesian-force-threshold-repeat/validation.json)

[第一次 ROS 包](../../../results/gazebo-fr3-hfs-cartesian-force-ff2153e/bag/metadata.yaml) · [力控遥测 CSV](../../../results/gazebo-fr3-hfs-cartesian-force-ff2153e/force_tracking.csv) · [关节状态 CSV](../../../results/gazebo-fr3-hfs-cartesian-force-ff2153e/joint_states.csv) · [解析接触 CSV](../../../results/gazebo-fr3-hfs-cartesian-force-ff2153e/contact.csv) · [启动日志](../../../results/gazebo-fr3-hfs-cartesian-force-ff2153e/launch.log) · [第二次 ROS 包](../../../results/gazebo-fr3-hfs-cartesian-force-ff2153e-repeat/bag/metadata.yaml)

## 1 kHz 基线图

去皮阶段第 7 轴速度与其余六轴的最大速度，虚线为静止判据的 0.02 rad/s 阈值。 [PDF](../../figures/gazebo-fr3-hfs-cartesian-force/tare.pdf)

![去皮期间的关节速度](../../figures/gazebo-fr3-hfs-cartesian-force/tare.png)

去皮期间的估计力、解析法向力和球底间隙。参考力和压紧指令始终为零。 [PDF](../../figures/gazebo-fr3-hfs-cartesian-force/force.pdf)

![估计力和球底间隙](../../figures/gazebo-fr3-hfs-cartesian-force/force.png)

七轴相对激活姿态的位置偏差、关节速度和球心与末端的 Z 向速度。20 mm/s 的阈值作用于末端 Z 向速度。图中包含超时后的约 0.4 s，力矩指令逐步归零时第 7 轴继续漂移。 [PDF](../../figures/gazebo-fr3-hfs-cartesian-force/motion.pdf)

![七轴运动与竖直速度](../../figures/gazebo-fr3-hfs-cartesian-force/motion.png)

重力补偿前的七轴控制器力矩指令和 Gazebo 关节力矩状态。 [PDF](../../figures/gazebo-fr3-hfs-cartesian-force/effort.pdf)

![控制器指令和 Gazebo 关节力矩](../../figures/gazebo-fr3-hfs-cartesian-force/effort.png)
