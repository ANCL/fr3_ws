# FR3 HFS 竖直工具轴力控仿真

[English](../gazebo-fr3-hfs-vertical.md) | [简体中文](gazebo-fr3-hfs-vertical.md)

本试验在 Gazebo 中对照竖直腕部跟踪与 HFS 原版关节保持。两版均由第 2、4 关节调节基座 Z 向接触力。工具轴倾角 $\theta$ 定义为工具杆与水平台面朝下法向的夹角。

## 快速开始

在已构建的工作区启动 2 N 垂直版。力控结束后，Gazebo 窗口继续显示场景。

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-force-hfs.launch.py wrist:=vertical gui:=true \
  output_dir:="$PWD/results/hfs-force-vertical-gui"
```

机械臂从球头悬在平面上方的姿态开始，先对力估计去皮，再逐渐加压。力控期间第 5、6 关节跟踪竖直工具轴参考。加上 `case:=run12` 可运行 10 N。用 `wrist:=aligned-hold` 启动使用同一对准姿态的原版。省略该参数可使用原版控制器和 HFS 原初态。 [启动入口](../../../src/fr3_hmfc/launch/cartesian-force-hfs.launch.py)

## 模型与接触

| 项目 | 仿真设置 |
| --- | --- |
| 运行环境 | ROS 2 Jazzy、Gazebo Harmonic 8.15.0、Pinocchio 4.1.0。物理步长 50 µs，控制周期 200 µs。 |
| 机械臂与工具 | 七轴 FR3、固定手指的官方 Franka Hand，以及安装在法兰 +Z 方向刚性杆上的 25 mm 球头。软件末端原点距法兰约 103 mm。 |
| 配对初态 | 以 HFS Run 12 姿态为基准，第 5、6 关节初值分别为 0.00178 和 2.14 rad。校准台面至约 210 mm，实测初始球底间隙为 0.100 mm。 |
| 接触 | 压入深度 $\delta>0$ 时，解析模型在球心施加向上的法向反力 $F_n=\max(0,k\delta-cv_z)$。刚度为 $10^6$ N/m，阻尼为 $10^3$ N·s/m，切向摩擦为零。 |

[HFS 模型](../../models/zh-cn/gazebo-fr3-hfs.md) · [对准初态配置](../../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs_vertical_initial.json) · [接触参数](../../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs_contact.yaml)

## 接口与控制

Gazebo 版加载 `fr3_contact_controller/CartesianForceVerticalController`。它沿用 libfranka 副本的腕部几何解算，并使用 Pinocchio 计算关节轴和法兰姿态。第 5 关节先将第 6 关节轴转至水平，第 6 关节再将工具杆对准基座 $-Z$。腕部速度参考抵消第 1 至第 4 关节产生的水平角速度。第 5、6 关节沿用现有 PD 增益，跟踪新的位置和速度参考。第 7 关节继续保持激活角度，原版的去皮、力曲线、力矩限幅和 20 mm 工作空间保护均用于垂直版。 [ROS 2 控制器](../../../src/fr3_joint_controller/src/cartesian_force_controller.cpp)

| 接口 | 用途 |
| --- | --- |
| `/cartesian_force_controller/force_tracking` | 记录力参考 $F_\mathrm{ref}$、去皮力估计 $\hat F$、压紧指令、软件末端 X/Z 位置、状态及重力补偿前的七轴力矩指令。遥测配置周期为 20 ms。 |
| `/joint_states` | Gazebo 的七轴关节位置、速度和力矩。用关节位置与生成的 URDF 重建工具轴倾角。 |
| `contact.csv` | 独立记录球头的解析反力 $F_n$、各记录间隔内的力峰值、球心速度和间隙。HFS 后端按动力学残差估计反馈力，并使用 5 Hz 低通滤波。 |

[HFS 仿真硬件后端](../../../src/fr3_hmfc/src/gazebo-fr3-hfs-hardware.cpp) · [原版 HFS 力控与信号](gazebo-fr3-hfs-cartesian-force.md)

## 构建与录制

首次构建用 `./scripts/build.sh`。修改控制器或启动配置后，可重建 `fr3_contact_controller` 和 `fr3_hmfc`。两版沿用 0.2 和 0.5 的 PI 增益。2 N 工况的升力、平台和卸载各计划 2 s。10 N 工况的升力和卸载各计划 0.10 s，平台计划 5.80 s。配置在重新启动后生效。

录制时指定新的输出目录。以下示例录制 2 N 垂直版。

```bash
out="$PWD/results/hfs-force-vertical-repeat/default-vertical"
ros2 launch fr3_hmfc cartesian-force-hfs.launch.py wrist:=vertical \
  gui:=false auto_activate:=false output_dir:="$out"
```

另开终端加载同一仿真环境并设置相同的 `out`。加载控制器并启动录包，等录包器订阅后再激活。

```bash
ros2 run controller_manager spawner cartesian_force_controller --inactive
ros2 bag record --use-sim-time --storage sqlite3 -o "$out/bag" \
  --topics /joint_states /cartesian_force_controller/force_tracking
# 等录包器订阅后在另一个终端运行。
ros2 control set_controller_state cartesian_force_controller active
```

收到终止状态且力矩归零后，再记录至少 0.4 s 仿真时间。将 `ros2 control list_controllers` 和 `ros2 control list_hardware_interfaces` 的输出保存为运行目录下的 `list_controllers.txt` 和 `list_hardware_interfaces.txt`。先停止录包，再关闭 Gazebo 以写完接触日志。分析时将配对运行存放在同一路径下的 `<case>-aligned-hold` 和 `<case>-vertical` 子目录。

```bash
python3 scripts/gazebo_fr3_hfs_vertical_report.py results/hfs-force-vertical default
python3 scripts/gazebo_fr3_hfs_vertical_report.py results/hfs-force-vertical run12
```

[2 N 参数](../../../src/fr3_hmfc/config/cartesian-force-hfs.yaml) · [10 N 覆盖参数](../../../src/fr3_hmfc/config/cartesian-force-hfs-run12.yaml) · [分析与绘图脚本](../../../scripts/gazebo_fr3_hfs_vertical_report.py)

## 验证与结果

四轮无界面试验均进入 `complete`，终止力矩指令均降至零。每组配对试验共用初始关节角、台高、PI 参数和力参考曲线。峰值倾角覆盖控制器激活到终止。倾角均方根取力控阶段，力均方根误差取参考力恒定的平台段。

| 力目标 | 控制器 | 峰值倾角 | 倾角均方根 | 平台反馈力均方根误差 | 平台解析反力均方根误差 | 采样平台时长 |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| 2 N | 对准后保持 | 0.0428° | 0.0332° | 0.00829 N | 0.00821 N | 1.98 s |
| 2 N | 垂直跟踪 | 0.0678° | 0.0542° | 0.00823 N | 0.00814 N | 1.98 s |
| 10 N | 对准后保持 | 0.382° | 0.295° | 0.316 N | 0.0579 N | 5.77 s |
| 10 N | 垂直跟踪 | 0.342° | 0.333° | 0.318 N | 0.0552 N | 5.78 s |

2 N 下，垂直版的两项倾角指标均高于原版。10 N 下，垂直版的峰值倾角降低约 10.3%，倾角均方根升高。垂直版在平台段稳定于约 0.342°，原版倾角逐步上升，在平台末段超过垂直版。同一目标力下，两版的反馈力均方根误差接近。

垂直版在两种平台末尾 1 s 内的第 6 关节平均力矩指令分别为 −0.177 N·m 和 −0.896 N·m。按比例项估算的偏差 $|u_6|/150$ 约为 0.0677° 和 0.342°，与载荷下的残余倾角一致。垂直版两轮软件末端 X 向最大位移分别为 0.222 mm 和 5.27 mm。四轮均保有杆部间隙，且未触发工作空间保护。试验采用水平无摩擦解析接触模型。

![10 N 工具轴倾角和腕部关节位置](../../../results/hfs-force-vertical/run12-comparison/orientation.png)

### Run 12 实机对照，工作空间上限 20 mm

图中的 FR3 曲线取自原 Run 12 实机录包，HFS 曲线取自本报告的 10 N 垂直版。时间以各自进入力控为零点，X 向位移以各自首帧控制器遥测为基准。第二张图放大力控开始后的 0.200 s，显示首次接触、仿真球底间隙和竖直速度。

![Run 12 实机与垂直版的力跟踪、压紧指令和 X 向位移](../../figures/gazebo-fr3-hfs-vertical/run12_comparison.png)

![Run 12 实机与垂直版的首次接触、仿真球底间隙和竖直速度](../../figures/gazebo-fr3-hfs-vertical/run12_impact.png)

[对照 PDF](../../figures/gazebo-fr3-hfs-vertical/run12_comparison.pdf) · [首次接触 PDF](../../figures/gazebo-fr3-hfs-vertical/run12_impact.pdf) · [指标](../../../results/hfs-force-vertical/run12-vertical/run12_comparison.json) · [对照脚本](../../../scripts/gazebo_fr3_hfs_run12_comparison.py)

## 曲线与源数据

| 力目标 | 配对对照 | 垂直版曲线与源数据 |
| --- | --- | --- |
| 2 N | [倾角与腕部位置](../../../results/hfs-force-vertical/default-comparison/orientation.pdf) · [位置与速度](../../../results/hfs-force-vertical/default-comparison/position-velocity.pdf) · [指标](../../../results/hfs-force-vertical/default-comparison/comparison.json) | [接触力与压紧指令](../../../results/hfs-force-vertical/default-vertical/figures/force.pdf) · [七轴位置与速度](../../../results/hfs-force-vertical/default-vertical/figures/motion.pdf) · [关节力矩](../../../results/hfs-force-vertical/default-vertical/figures/effort.pdf) · [录包与 CSV](../../../results/hfs-force-vertical/default-vertical/) |
| 10 N | [倾角与腕部位置](../../../results/hfs-force-vertical/run12-comparison/orientation.pdf) · [位置与速度](../../../results/hfs-force-vertical/run12-comparison/position-velocity.pdf) · [指标](../../../results/hfs-force-vertical/run12-comparison/comparison.json) | [接触力与压紧指令](../../../results/hfs-force-vertical/run12-vertical/figures/force.pdf) · [七轴位置与速度](../../../results/hfs-force-vertical/run12-vertical/figures/motion.pdf) · [关节力矩](../../../results/hfs-force-vertical/run12-vertical/figures/effort.pdf) · [录包与 CSV](../../../results/hfs-force-vertical/run12-vertical/) |

[2 N 原版对照数据](../../../results/hfs-force-vertical/default-aligned-hold/) · [10 N 原版对照数据](../../../results/hfs-force-vertical/run12-aligned-hold/)
