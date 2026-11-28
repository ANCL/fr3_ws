# HFS 笛卡尔混合控制 Run 04 摩擦对照

[English](../gazebo-fr3-hfs-hybrid-run04-friction.md) | [简体中文](gazebo-fr3-hfs-hybrid-run04-friction.md)

两次 HFS 仿真共用 Run 04 的起始状态、100 mm X 向轨迹和 3 N 力参考。球头与台面的解析摩擦系数分别设为 0 和 0.24。后者来自对 Run 04 关节力矩的反算，同一录包也用于实机曲线对比。[实机录包](../../../data/hybrid_run_04_0/hybrid_run_04_0.mcap)

## 快速开始

在已构建的工作区运行。机械臂完成运动、短时保持并卸载。Gazebo 窗口保持打开，直到关闭窗口或停止启动进程。

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-hybrid-hfs.launch.py case:=run04 gui:=true \
  friction_mu:=0.24 output_dir:="$PWD/results/hfs-hybrid-run04-friction-gui"
```

## 模型、接口与控制

| 项目 | 配对设置 |
| --- | --- |
| 机器人与工具 | 七轴 FR3、Franka Hand、直径 25 mm 的固定球头，以及标准 HFS 软件末端坐标系。 |
| 初态与台面 | 取实机力斜坡开始前 0.200 s 内六帧关节角的中位数。水平台面高度约为 176 mm，由 Run 04 力估计首次达到 0.500 N 时的球底位置估计。两次仿真的初始间隙均为 3.53 mm。 |
| 参考 | 3 N 压紧力，加压和卸载斜坡各 0.100 s。X 向五次轨迹在 40 s 内移动 100 mm，终点保持 1 s。 |
| 接触 | 解析球–平面模型沿用 HFS 法向刚度和阻尼。切向模型包含弹性黏着，切向力幅值上限为 `friction_mu` 与法向反力的乘积。 |
| 仿真频率 | ROS 2 Jazzy、Gazebo Harmonic、物理步长 50 µs，控制器管理器配置为 5 kHz。 |

两次运行使用同一个笛卡尔混合控制插件。遥测记录软件末端的 X/Z 位置和速度、去皮后的基座坐标系 Z 向力估计和 X/Z 控制输入。接触 CSV 记录仿真中的法向反力和切向摩擦力。Run 04 录包提供相同字段的控制器遥测和关节状态。[HFS 场景](../../models/zh-cn/gazebo-fr3-hfs.md) · [混合控制器](gazebo-fr3-hfs-cartesian-hybrid.md) · [接触插件](../../../src/fr3_hmfc/src/cartesian-fic1-sphere-contact.cpp)

## 配置与录包

[工况 YAML](../../../src/fr3_hmfc/config/cartesian-hybrid-hfs-run04.yaml) 设置行程和力斜坡时长。[初态 JSON](../../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs_hybrid_run04_initial.json) 保存姿态、台高和源录包校验值。[启动文件](../../../src/fr3_hmfc/launch/cartesian-hybrid-hfs.launch.py) 将摩擦系数传给解析接触场景。

使用新的输出目录和已加载仿真环境的终端复测。启动时设置 `gui:=false auto_activate:=false`，另开终端将 `out` 设为相同输出目录，先开始录包。

```bash
ros2 bag record --use-sim-time --storage mcap -o "$out/bag" \
  --topics /joint_states /cartesian_hybrid_controller/force_tracking
```

在另一个已加载环境的终端中加载控制器。等录包订阅两个话题后再激活。

```bash
ros2 run controller_manager spawner cartesian_hybrid_controller --inactive
ros2 control set_controller_state cartesian_hybrid_controller active
```

录到 `complete` 后停止录包和仿真。分别用 `friction_mu:=0` 和 `friction_mu:=0.24` 运行，输出目录命名为同一根目录下的 `mu000` 与 `mu024`。从工作区根目录执行对照脚本。

```bash
python3 scripts/gazebo_fr3_hfs_hybrid_run04_comparison.py results/hfs-hybrid-run04-friction
```

## 验证与结果

两组均在力斜坡开始后 41.1 s 到达 `complete`，关节力矩指令归零。核对生成的场景、控制器参数与初态后，两组模型参数中只有摩擦系数不同。接触日志确认 0.24 工况产生了切向力和滑动，核对了库仑摩擦上限。

三组记录以力斜坡起点为时间零点。X/Z 位置均取相对于各组软件末端起点的位移。将仿真反馈插值到 Run 04 的采样时刻，计算相对实机的均方根误差。

| 信号 | 全过程，$\mu=0$ | 全过程，$\mu=0.24$ | 5–35 s，$\mu=0$ | 5–35 s，$\mu=0.24$ |
| --- | ---: | ---: | ---: | ---: |
| X 向位移（mm） | 1.54 | 1.32 | 1.59 | 1.36 |
| Z 向位移（mm） | 0.271 | 0.271 | 0.259 | 0.258 |
| X 向速度（mm/s） | 1.43 | 1.29 | 1.22 | 1.22 |
| Z 向速度（mm/s） | 1.09 | 1.12 | 0.627 | 0.627 |
| Z 向力估计（N） | 0.844 | 0.888 | 0.466 | 0.550 |

加入摩擦后，X 向位移的全过程误差下降 14.6%。40 s 时，实机移动 98.2 mm，无摩擦组移动 100 mm，摩擦组移动 99.7 mm。X 向速度的全过程误差下降 9.99%，滑动段的速度误差基本一致。第一秒记录到的 X 向峰值速度分别为实机 31.5 mm/s、无摩擦组 37.4 mm/s、摩擦组 26.6 mm/s。

Z 向力估计在两个时间窗内均比无摩擦组更偏离实机。5–35 s 的均值分别为实机 2.73 N、无摩擦组 3.00 N、摩擦组 3.13 N。第一秒记录到的峰值分别为 9.76 N、8.53 N、7.32 N，取自约每 20 ms 记录一次的控制器反馈。

滑动段仿真 X 向摩擦力中位数为 −0.751 N。仿真 X 向控制输入中位数由 0.00138 N 增至 0.784 N，实机为 4.90 N。Run 04 的录包提供 X 向控制输入与 Z 向力估计。X 向接触力来自仿真的接触日志。

### 法向力增量的准静态推导

令 $J_E$ 和 $J_C$ 分别为软件末端与球面接触点的基座坐标系 X–Z 平移雅可比，均取关节 2、4 对应的列。接触点的平移速度在球心速度上加上 $\boldsymbol{\omega}\times(-R\mathbf e_z)$，其中 $R$ 为球头半径。法向力的作用线经过球心，在球心或接触点计算得到的力矩相同。摩擦力作用在球面接触点。[控制器力矩映射](../../../src/fr3_joint_controller/src/cartesian_force_controller.cpp#L634) · [接触力及力矩](../../../src/fr3_hmfc/src/cartesian-fic1-sphere-contact.cpp#L99)

在重力补偿下，保留两个主动关节上的指令力矩和接触力矩，近似描述滑动段的平衡。令 $u=[u_x,u_z]^{\mathsf T}$ 为控制指令，$f=[F_{t,x},F_n]^{\mathsf T}$ 为环境对机器人的接触力，则有

$$
J_E^{\mathsf T}u+J_C^{\mathsf T}f\simeq 0,
\qquad
A=J_C^{-\mathsf T}J_E^{\mathsf T},
\qquad
F_{n,\mathrm{qs}}=A_{22}F_d-A_{21}u_x .
$$

本工况的两个 Z 向力反馈增益均为零，滑动段采用 $u_z=-F_d$ 的压紧前馈，其中 $F_d=3\,\mathrm N$。由于 $J_E$ 和 $J_C$ 对应不同的作用点，X 向指令也进入法向力平衡。两组的 $-A_{21}$ 中位数均为 0.157，因此约 0.783 N 的额外 X 向指令对应约 0.123 N 的法向力增量。

将两组仿真的七轴关节位置插值到 Run 04 在 5–35 s 内的遥测时刻，逐点重算两个雅可比，并用相同时刻的 X/Z 指令计算准静态法向力。预测的平均增量为 0.124 N，与两组仿真接触日志的平均法向反力增量在三位有效数字下一致。[无摩擦接触日志](../../../results/hfs-hybrid-run04-friction/mu000/contact.csv) · [有摩擦接触日志](../../../results/hfs-hybrid-run04-friction/mu024/contact.csv)

| 5–35 s 法向力 | $\mu=0$（N） | $\mu=0.24$（N） | 增量（N） |
| --- | ---: | ---: | ---: |
| 准静态预测 | 3.01 | 3.13 | 0.124 |
| 解析接触日志 | 3.01 | 3.13 | 0.124 |

![软件末端位移、速度与 X 向跟踪误差](./assets/run04/mu000-mu024-motion.png)

![Z 向力估计、X/Z 控制力指令及仿真切向接触力](./assets/run04/mu000-mu024-force.png)

### 力图的子图说明

| 从上到下 | 信号 | 含义 |
| --- | --- | --- |
| 第 1 行 | $\hat F_z$ | 去皮后的基座 Z 向外力估计，正值对应球头受到的向上外力。黑色点线为正值压紧力参考 $F_d(t)$。 |
| 第 2 行 | $u_x$ | 以软件末端为参考点、用于跟踪 X 向轨迹的控制力指令，沿基座 X 轴。 |
| 第 3 行 | $u_z$ | 以软件末端为参考点的 Z 向控制力指令，向下压紧时为负。 |
| 第 4 行 | $F_{t,x}$ | 台面对球头接触点的 X 向摩擦力，取自仿真的解析接触日志。本行只有仿真曲线。 |

第一秒局部图的第 1 行同样是 $\hat F_z$，第 2、3 行依次为软件末端的 X、Z 向速度。解析法向反力 $F_n$ 保存在接触日志的 `force_N` 列。

运动曲线 [PNG](../../figures/gazebo-fr3-hfs-hybrid-run04-friction/run04-motion.png) · [PDF](../../figures/gazebo-fr3-hfs-hybrid-run04-friction/run04-motion.pdf) ｜ 力与控制输入 [PNG](../../figures/gazebo-fr3-hfs-hybrid-run04-friction/run04-force.png) · [PDF](../../figures/gazebo-fr3-hfs-hybrid-run04-friction/run04-force.pdf) ｜ [第一秒局部曲线 PDF](../../figures/gazebo-fr3-hfs-hybrid-run04-friction/run04-impact.pdf)

[七轴关节位置](../../figures/gazebo-fr3-hfs-hybrid-run04-friction/run04-joint-position.pdf) · [七轴关节速度](../../figures/gazebo-fr3-hfs-hybrid-run04-friction/run04-joint-speed.pdf) · [七轴关节力矩](../../figures/gazebo-fr3-hfs-hybrid-run04-friction/run04-joint-effort.pdf)

[对照指标](../../../results/hfs-hybrid-run04-friction/comparison.json) · [分析脚本](../../../scripts/gazebo_fr3_hfs_hybrid_run04_comparison.py) · [无摩擦 MCAP](../../../results/hfs-hybrid-run04-friction/mu000/bag/bag_0.mcap) · [有摩擦 MCAP](../../../results/hfs-hybrid-run04-friction/mu024/bag/bag_0.mcap) · [无摩擦接触日志](../../../results/hfs-hybrid-run04-friction/mu000/contact.csv) · [有摩擦接触日志](../../../results/hfs-hybrid-run04-friction/mu024/contact.csv)

## 摩擦系数 0.46 扩展工况

追加仿真沿用 `case:=run04` 的初态、台面、100 mm 轨迹、3 N 力参考和控制器配置。设为 `friction_mu:=0.46`，按前述步骤录包，输出目录命名为与 `mu000`、`mu024` 同级的 `mu046`。三组仿真共用原 Run 04 实机录包作为对照。

```bash
python3 scripts/gazebo_fr3_hfs_hybrid_run04_comparison.py \
  results/hfs-hybrid-run04-friction --include-mu046
```

该命令额外生成 `comparison-with-mu046.json`，四组曲线保存在所选结果目录的 `figures-with-mu046/` 下。

0.46 工况在 41.1 s 到达 `complete`，关节力矩指令归零。核对生成的模型、世界文件和控制器配置，三组的差异限于摩擦系数和输出路径。按同一个力斜坡时间原点和 Run 04 的采样时刻计算误差。较早的两次运行在关节状态时间戳出现间隙时进入 `invalid_state`。完整运行将状态查询移到了录包结束后。

| 相对 Run 04 的 RMSE | $\mu=0$ | $\mu=0.24$ | $\mu=0.46$ |
| --- | ---: | ---: | ---: |
| X 向位移，全过程（mm） | 1.54 | 1.32 | 1.10 |
| X 向位移，5–35 s（mm） | 1.59 | 1.36 | 1.13 |
| X 向速度，全过程（mm/s） | 1.43 | 1.29 | 1.34 |
| X 向速度，5–35 s（mm/s） | 1.22 | 1.22 | 1.22 |
| Z 向力估计，全过程（N） | 0.844 | 0.888 | 0.949 |
| Z 向力估计，5–35 s（N） | 0.466 | 0.550 | 0.647 |

摩擦系数从 0.24 增至 0.46 后，X 向位移 RMSE 全过程下降 0.219 mm（16.6%），在 5–35 s 下降 0.230 mm。0.46 工况在 40 s 时移动了 99.5 mm，实机移动了 98.2 mm。全过程 X 向速度 RMSE 比 0.24 工况增加 0.0489 mm/s，比无摩擦工况低 0.0945 mm/s。三组在滑动段的速度误差基本相同。

相对 0.24 工况，0.46 工况的 Z 向力 RMSE 全过程增加 0.0607 N，滑动段增加 0.0970 N。相对无摩擦工况，增量分别为 0.105 N 和 0.181 N。5–35 s 内，三组仿真的力估计均值依次为 3.00 N、3.13 N 和 3.25 N，实机均值为 2.73 N。按 Run 04 采样时刻计算的平均有符号力误差依次为 +0.279 N、+0.404 N 和 +0.527 N。

![三档摩擦系数与实机 Run 04 的 X/Z 运动对照](./assets/run04/mu000-mu024-mu046-motion.png)

![三档摩擦系数与实机 Run 04 的 Z 向力估计、X/Z 控制力指令及仿真切向接触力](./assets/run04/mu000-mu024-mu046-force.png)

力图从上到下依次为 Z 向外力估计 $\hat F_z$、X 向控制力指令 $u_x$、Z 向控制力指令 $u_z$ 和仿真 X 向摩擦力 $F_{t,x}$。第一秒局部图从上到下为 $\hat F_z$、$v_x$ 和 $v_z$。

运动曲线 [PNG](../../figures/gazebo-fr3-hfs-hybrid-run04-mu046/run04-motion.png) · [PDF](../../figures/gazebo-fr3-hfs-hybrid-run04-mu046/run04-motion.pdf) ｜ 力与控制输入 [PNG](../../figures/gazebo-fr3-hfs-hybrid-run04-mu046/run04-force.png) · [PDF](../../figures/gazebo-fr3-hfs-hybrid-run04-mu046/run04-force.pdf) ｜ [第一秒局部曲线 PDF](../../figures/gazebo-fr3-hfs-hybrid-run04-mu046/run04-impact.pdf)

[七轴关节位置](../../figures/gazebo-fr3-hfs-hybrid-run04-mu046/run04-joint-position.pdf) · [七轴关节速度](../../figures/gazebo-fr3-hfs-hybrid-run04-mu046/run04-joint-speed.pdf) · [七轴关节力矩](../../figures/gazebo-fr3-hfs-hybrid-run04-mu046/run04-joint-effort.pdf)

[四组对照指标](../../../results/hfs-hybrid-run04-friction/comparison-with-mu046.json) · [0.46 录包](../../../results/hfs-hybrid-run04-friction/mu046/bag/bag_0.mcap) · [0.46 接触日志](../../../results/hfs-hybrid-run04-friction/mu046/contact.csv)
