# FR3 HFS IAC1E2

[English](../gazebo-fr3-hfs-iac1e2.md) | [简体中文](gazebo-fr3-hfs-iac1e2.md)

IAC1E2 控制器跟踪球心的水平轨迹，目标压缩力为 3 N。HFS 台面水平，有效倾角初值设为 5°。

## 快速开始

在已构建的工作空间中启动仿真。控制器将力矩降为零后，Gazebo 窗口继续显示场景。

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-hybrid-iac1-hfs.launch.py gui:=true \
  output_dir:="$PWD/results/gazebo-fr3-hfs-cartesian-hybrid-iac1-gui"
```

控制器先在无接触状态下去零，再建立接触并跟踪 40 s 的五次轨迹。关闭窗口或按 Ctrl+C 结束 Gazebo。[启动入口](../../../src/fr3_hmfc/launch/cartesian-hybrid-iac1-hfs.launch.py)

## 模型与接触

HFS 场景采用七关节 FR3、Franka Hand 和固定的 25 mm 球头。控制器的 X/Z 任务点设在球心，沿法兰 Z 轴偏置 179 mm。初始球面间隙为 0.100 mm。解析接触沿经过球心的法线施加反力，法向刚度为 $10^6$ N/m，阻尼为 $10^3$ N·s/m，切向力为零。仿真后端提供重力补偿。[HFS 场景](../../models/zh-cn/gazebo-fr3-hfs.md) · [硬件后端](../../../src/fr3_hmfc/src/gazebo-fr3-hfs-hardware.cpp)

80 mm 参考满足 0.30 rad 主动关节行程限制。其余关节固定在 HFS 初始构型时，逆运动学给出的第 4 关节行程在 80 mm 轨迹上为 0.248 rad，在 100 mm 轨迹上为 0.312 rad。

## 控制器与接口

控制器以关节 2 和 4 对应的球心 X/Z 雅可比构造约化任务空间惯量。其余五个关节分别通过关节反馈跟踪激活时的位置。Pinocchio 提供质量矩阵和科氏项。控制器沿主动关节速度中心差分计算雅可比和任务空间惯量的时间导数。

建立接触后，控制器计算 IAC1E2 的动量修正、任务空间指令与更新律。

$$
\bar\theta=\hat\theta-\gamma T_c^T\Lambda\dot p,\quad
F=\eta+\Lambda u_p-\bar n u_f,\quad
\dot{\hat\theta}=\gamma T_c^T(\Lambda u_p+\dot\Lambda\dot p+\bar n(f_m-u_f)).
$$

直接力反馈为 $u_f=f_d+k_f(f_d-f_m)$，设 10 N 上限。$J^TF$ 映射后的关节力矩受幅值与变化率限制。控制权交接完成且主动关节指令未受限时，估计器用前向欧拉法更新。理论采用刚性接触、精确测力与理想执行的连续时间模型。本工况采用柔顺接触、滤波力估计和离散控制。[理论](../../../../hmfc/docs/zh-cn/TCST26-1104.md#iac1e2) · [IAC1E2 核心](../../../src/fr3_joint_controller/src/cartesian_hybrid_iac1_controller.cpp) · [ROS 2 插件](../../../src/fr3_joint_controller/src/cartesian_force_controller.cpp)

| 接口 | 信号 |
| --- | --- |
| `fr3_tcp/force.{x,y,z}` | HFS 后端将关节动力学残差换算为刚度坐标系力，其中关节力矩残差经 5 Hz 滤波。控制器将力转到基座坐标、去零，再求 X/Z 幅值。 |
| `/cartesian_hybrid_iac1_controller/force_tracking` | 力参考与反馈、X/Z 参考与实测运动、任务空间指令、控制阶段、估计状态与重力补偿前的七关节力矩指令。 |
| `/joint_states` | 七关节的位置、速度和测得力矩。 |
| `/clock`、`contact.csv` | Gazebo 仿真时钟，以及独立的球心运动与接触反力。 |

## 配置、构建与录制

启动入口继承控制器默认参数，并覆盖 HFS 任务点变换、80 mm 参考和 5° 初始角。基线增益为 $k_p=25$、$k_v=22$、$k_f=1$ 和 $\gamma=0.001$。启动时传入 `adaptation_gamma:=0.04` 可复现增益对照。物理步长为 50 µs，控制器配置更新频率为 5 kHz。接触插件以 1 kHz 记录，控制器约每 20 ms 仿真时间发布一次遥测。[控制器默认配置](../../../src/fr3_joint_controller/cartesian_hybrid_iac1_controller.yaml) · [HFS 工况配置](../../../src/fr3_hmfc/config/cartesian-hybrid-iac1-hfs.yaml)

已有工作空间可重建两个相关包。录包时关闭自动激活。

```bash
source scripts/simulation_env.sh
colcon build --symlink-install --packages-select fr3_contact_controller fr3_hmfc \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
source scripts/simulation_env.sh
out="$PWD/results/gazebo-fr3-hfs-cartesian-hybrid-iac1-repeat"
ros2 launch fr3_hmfc cartesian-hybrid-iac1-hfs.launch.py gui:=false \
  auto_activate:=false output_dir:="$out"
```

在第二个终端加载相同环境和 `out`，再启动录包。

```bash
ros2 run controller_manager spawner cartesian_hybrid_iac1_controller --inactive
ros2 bag record --use-sim-time --storage sqlite3 -o "$out/bag" \
  --topics /joint_states /cartesian_hybrid_iac1_controller/force_tracking
```

订阅两个话题后，在第三个终端激活控制器并保存接口列表。各终端使用相同环境和 `out`。

```bash
ros2 control set_controller_state cartesian_hybrid_iac1_controller active
ros2 control list_controllers > "$out/list_controllers.txt"
ros2 control list_hardware_interfaces > "$out/list_hardware_interfaces.txt"
```

记录到控制器完成且力矩降为零，再按 Ctrl+C 停止录包与 Gazebo，然后分析数据。

```bash
python3 scripts/gazebo_fr3_hfs_iac1e2_report.py "$out"
```

## 验证与结果

将编译后的控制器用于五组 HFS 构型和不同方向的主动关节速度，与独立公式计算对照。关节力矩的最大差为 $6.04\times10^{-14}$ N·m，估计器更新率的最大差为 $9.61\times10^{-16}$ rad/s。[公式核对记录](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/formula_check.txt)

无界面 Gazebo 仿真在激活后 0.364 s 确认接触，并在 40.4 s 进入 `complete`。七个关节力矩指令均降至零。确认接触后的压缩指令逐样本符合未饱和的直接力反馈公式。

| 指标 | 仿真结果 |
| --- | ---: |
| X 向参考与实测行程 | 80 mm 与 81.4 mm |
| X 向位置均方根误差与末端误差 | 1.39 mm 与 +1.41 mm |
| X 与 Z 向速度均方根误差 | 0.206 mm/s 与 0.00428 mm/s |
| 有效倾角 | 从 5° 降至 4.45° |
| 稳定段法向反力均值与相对 3 N 的均方根误差 | 2.91 N 与 0.0947 N |
| 确认接触后的最小法向反力 | 2.88 N |
| 初触峰值 | 11.5 N，出现在 0.332 s |
| 第 2、4 关节最大行程 | 0.200 rad 与 0.250 rad |

力峰出现在 IAC1E2 开始跟踪前的接触建立阶段。稳定段力统计从确认接触 0.5 s 后开始。使用时间戳偏移的中位数对齐控制器和 Gazebo，完成前的最大剩余对齐偏差为 0.300 ms。

[位置与速度 PDF](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/figures/tracking.pdf) · [接触力与任务空间指令 PDF](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/figures/force-and-wrench.pdf) · [估计器 PDF](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/figures/adaptation.pdf) · [关节运动 PDF](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/figures/joints.pdf) · [关节力矩 PDF](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/figures/effort.pdf)

[验证指标](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/validation.json) · [ROS bag](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/bag/metadata.yaml) · [控制器遥测](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/iac1e2_tracking.csv) · [接触日志](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/contact.csv) · [分析脚本](../../../scripts/gazebo_fr3_hfs_iac1e2_report.py)

## 自适应增益对照

对照沿用 80 mm 参考、40 s 接触运行时间、5° 有效角初值和 3 N 力目标。按基线约 2.91 N 的反力和理想小角度方程 $\dot z\simeq-\gamma fz$ 估算，40 s 内达到 0.1° 所需增益约为 0.0337。本次取 $\gamma=0.04$。

复现时使用新的输出目录，按相同顺序录包和激活。

```bash
out="$PWD/results/gazebo-fr3-hfs-cartesian-hybrid-iac1-gamma004-repeat"
ros2 launch fr3_hmfc cartesian-hybrid-iac1-hfs.launch.py gui:=false \
  auto_activate:=false adaptation_gamma:=0.04 output_dir:="$out"
```

两次录包完成且基线已处理后，生成高增益结果和对照。

```bash
python3 scripts/gazebo_fr3_hfs_iac1e2_report.py "$out" \
  --baseline "$PWD/results/gazebo-fr3-hfs-cartesian-hybrid-iac1"
```

核对生成文件后，确认两次控制器参数的差异仅为 $\gamma$，机器人与场景模型一致。两次仿真均在持续正反力下完成 40 s 接触运行，随后七关节力矩指令降至零。对照时间从首个确认接触的遥测样本开始。力误差用独立法向反力计算，统计区间从该样本后 0.5 s 到跟踪结束。

| 指标 | $\gamma=0.001$ | $\gamma=0.04$ |
| --- | ---: | ---: |
| 末端有效倾角绝对误差 | 4.45° | 0.0427° |
| 首次进入并保持在 0.1° 内所用时间 | 超过 40 s | 32.9 s |
| X 向位置均方根误差 | 1.39 mm | 0.449 mm |
| X 向末端位置误差 | +1.41 mm | +0.0142 mm |
| Z 向位置均方根误差 | 0.535 µm | 0.610 µm |
| 法向反力相对 3 N 的均方根误差 | 0.0947 N | 0.0310 N |
| 最后一秒的平均法向反力 | 2.91 N | 3.00 N |

增益提高后，X 向位置均方根误差降低 67.8%，法向力均方根误差降低 67.2%。Z 向位置均方根误差增加 0.0744 µm，与反力接近 3 N 时柔顺接触产生的额外压缩量同量级。两次运行的初触力峰值均为 11.5 N，出现在倾角自适应开始前。

[对照曲线](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-gamma004/figures/gain-comparison.pdf) · [对照指标](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-gamma004/gain_comparison.json) · [高增益验证指标](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-gamma004/validation.json) · [ROS bag](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-gamma004/bag/metadata.yaml)
