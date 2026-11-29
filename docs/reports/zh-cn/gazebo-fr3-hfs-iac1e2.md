# FR3 HFS IAC1E2

[English](../gazebo-fr3-hfs-iac1e2.md) | [简体中文](gazebo-fr3-hfs-iac1e2.md)

在 HFS 水平台面上，IAC1E2 跟踪 40 s 内移动 80 mm 的球心轨迹，压紧力参考 $f_d=3\,\mathrm{N}$，有效角初值为 5°。报告包含无摩擦与滑动摩擦两组增益试验，以及竖直工具轴下的力反馈对照、腕部保持与竖直工具轴下的摩擦补偿。

## 1 启动仿真

在已构建的工作区启动无摩擦基线。控制器将力矩降为零后，Gazebo 窗口继续显示场景。启动时加入 `case:=friction` 并选用新的输出目录，即可运行摩擦工况。

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-hybrid-iac1-hfs.launch.py gui:=true \
  output_dir:="$PWD/results/gazebo-fr3-hfs-cartesian-hybrid-iac1-gui"
```

控制器先在无接触状态下去零，再建立接触并跟踪 40 s 的五次轨迹。关闭窗口或按 Ctrl+C 结束 Gazebo。[启动入口](../../../src/fr3_hmfc/launch/cartesian-hybrid-iac1-hfs.launch.py)

## 2 接触与控制

HFS 场景采用七关节 FR3、Franka Hand 和固定的 25 mm 球头。控制器的 X/Z 任务点设在球心，沿法兰 Z 轴偏置 179 mm。初始球面间隙为 0.100 mm。解析接触沿经过球心的法线施加反力 $f$，法向刚度为 $10^6$ N/m，阻尼为 $10^3$ N·s/m。启用摩擦时，接触插件在黏着阶段积分球面接触点的切向位移，并将试算切向力 $F_t$ 投影到 $\|F_t\|\leq\mu f$ 的库仑摩擦圆内，切向力作用在球心正下方的球面接触点。HfsHardware 后端提供重力补偿。[HFS 场景](../../models/zh-cn/gazebo-fr3-hfs.md) · [硬件后端](../../../src/fr3_hmfc/src/gazebo-fr3-hfs-hardware.cpp) · [解析接触实现](../../../src/fr3_hmfc/src/cartesian-fic1-sphere-contact.cpp)

80 mm 参考满足 0.30 rad 主动关节行程限制。其余关节固定在 HFS 初始构型时，逆运动学给出的第 4 关节行程在 80 mm 轨迹上为 0.248 rad，在 100 mm 轨迹上为 0.312 rad。

### 2.1 控制律与接口

子模块的 CartesianHybridIac1Controller 实现 IAC1E2。球心位置 $p=[p_1\;p_2]^T$ 与参考 $p_d$ 的两个分量分别对应基座坐标系的 X（切向）和 Z（法向）。位置误差为 $e_p=p_d-p$。4×2 跟踪图的前两排左列为切向（mm），右列为法向（µm）。第一排对比相对参考起点的实测与参考位移，第二排显示有符号位置误差。第三排左侧对比真实法向反力 $f$、控制器力反馈 $f_m$ 和参考力 $f_d$，右侧为参数跟踪。第四排左侧显示切向力分量 $F_{t,x},F_{t,y}$，右侧对比切向力幅值与库仑上限 $\mu f$。无摩擦工况的第四排为零。控制器以关节 2 和 4 对应的球心雅可比构造约化任务空间惯量。腕部保持工况下，其余五个关节分别通过关节反馈跟踪激活时的位置。Pinocchio 提供质量矩阵和科氏项。控制器沿主动关节速度中心差分计算雅可比和任务空间惯量的时间导数。

建立接触后，控制器计算 IAC1E2 的动量修正、任务空间指令与更新律。

$$
\beta=-\gamma T_c^T\Lambda\dot p,\quad \bar\theta=\hat\theta+\beta,\quad
F=\eta+\Lambda u_p-\bar n u_f,\quad
\dot{\hat\theta}=\gamma T_c^T(\Lambda u_p+\dot\Lambda\dot p+\bar n(f_m-u_f)).
$$

力误差为 $e_f=f_d-f_m$，压紧指令为 $u_f=f_d+k_f e_f$，设 10 N 上限。采用幅值反馈时，切向摩擦会计入去零后的 X/Z 力幅值。物理法向反力 $f$ 由接触日志独立记录。$J^TF$ 映射后的关节力矩受幅值与变化率限制。控制权交接完成且主动关节指令未受限时，估计器用前向欧拉法更新。理论采用刚性接触、精确测力与理想执行的连续时间模型。这些仿真采用柔顺接触、滤波力估计和离散控制。[理论](../../../../hmfc/docs/zh-cn/TCST26-1104.md#iac1e2带直接力反馈的任务空间控制) · [IAC1E2 核心](../../../src/fr3_joint_controller/src/cartesian_hybrid_iac1_controller.cpp) · [ROS 2 插件](../../../src/fr3_joint_controller/src/cartesian_force_controller.cpp)

| 接口 | 信号 |
| --- | --- |
| `fr3_tcp/force.{x,y,z}` | HFS 后端将关节动力学残差换算为刚度坐标系力，其中关节力矩残差经 5 Hz 滤波。控制器将力转到基座坐标系并去零，再取 X/Z 幅值或有符号的 Z 分量。 |
| `/cartesian_hybrid_iac1_controller/force_tracking` | 力参考与反馈、X/Z 参考与实测运动、任务空间指令、控制阶段、估计状态与重力补偿前的七关节力矩指令。 |
| `/joint_states` | 七关节的位置、速度和测得力矩。 |
| `/clock`、`contact.csv` | Gazebo 仿真时钟，以及独立的球心运动与接触反力。 |

## 3 录制与复核

启动入口继承控制器默认参数，并覆盖 HFS 任务点变换、80 mm 参考和 5° 初始角。基线增益为 $k_p=25$、$k_v=22$、$k_f=1$ 和 $\gamma=0.001$。验证环境为 ROS 2 Jazzy 和 Gazebo Harmonic，物理步长为 50 µs，控制器配置更新频率为 5 kHz。接触插件以 1 kHz 记录，控制器约每 20 ms 仿真时间发布一次遥测。[控制器默认配置](../../../src/fr3_joint_controller/cartesian_hybrid_iac1_controller.yaml) · [HFS 工况配置](../../../src/fr3_hmfc/config/cartesian-hybrid-iac1-hfs.yaml)

| 接触工况 | 启动参数 | 已验证的自适应增益 |
| --- | --- | --- |
| 无摩擦，$\mu=0$ | `case:=default` | 0.001、0.04 |
| 滑动摩擦，$\mu=0.4$ | `case:=friction` | 0.001、0.4 |
| 滑动摩擦与竖直工具轴，$\mu=0.4$ | `case:=friction wrist:=vertical`，配合 `force_feedback:=magnitude` 或 `force_feedback:=base-z` | 0.4 |
| 腕部保持摩擦补偿 | `case:=friction wrist:=hold friction_compensation:=true` / `friction_compensation:=estimated` | 0.4 |
| 摩擦补偿与竖直工具轴 | `case:=friction wrist:=vertical friction_compensation:=true` / `friction_compensation:=estimated` | 0.4 |

在启动命令中用 `adaptation_gamma:=值` 指定增益。图中时间以控制器激活为零点。归档指标 `end_x_error_mm` 采用实测减参考的符号。

各工况沿用相同的笛卡尔轨迹与力参考设置。竖直腕部工况使用 HFS 对准初态。腕部保持补偿使用滑动摩擦基线的初态。按下表在启动命令中设置工况和增益，并为每次运行选用新的输出目录。已有工作空间可重建两个相关包。录包时关闭自动激活。

```bash
source scripts/simulation_env.sh
colcon build --symlink-install --packages-select fr3_contact_controller fr3_hmfc \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
source scripts/simulation_env.sh
out="$PWD/results/gazebo-fr3-hfs-cartesian-hybrid-iac1-repeat"
ros2 launch fr3_hmfc cartesian-hybrid-iac1-hfs.launch.py case:=default adaptation_gamma:=0.001 \
  gui:=false auto_activate:=false output_dir:="$out"
```

在第二个终端加载相同环境和 `out`，再启动录包。

```bash
ros2 run controller_manager spawner cartesian_hybrid_iac1_controller --inactive
ros2 bag record --use-sim-time --storage sqlite3 -o "$out/bag" \
  --topics /joint_states /cartesian_hybrid_iac1_controller/force_tracking
```

订阅两个话题后，在第三个终端激活控制器。运行完成且力矩降至零后，在 Gazebo 仍运行时保存接口列表。各终端使用相同环境和 `out`。

```bash
ros2 control set_controller_state cartesian_hybrid_iac1_controller active
# 仿真完成且力矩归零后
ros2 control list_controllers > "$out/list_controllers.txt"
ros2 control list_hardware_interfaces > "$out/list_hardware_interfaces.txt"
```

记录到控制器完成且力矩降为零，再按 Ctrl+C 停止录包与 Gazebo，然后分析数据。

```bash
python3 scripts/gazebo_fr3_hfs_iac1e2_report.py "$out"
```

## 4 全信息实机基线

FR3 Run 04 在水平台面上运行笛卡尔混合控制器。沿用 FIC 1 的记号，已知单位切向 $T=[1\;0]^T$ 和单位法向 $n=[0\;1]^T$ 分别沿基座 X 和 Z。任务点 $p=[p_1\;p_2]^T$ 为软件末端，切向参考 $p_{d,1}$ 在 40 s 内按五次轨迹移动 100 mm，随后保持 1 s。后续 IAC1E2 仿真的任务点为球心，参考行程为 80 mm。[FIC 1 记号](../../../../hmfc/docs/zh-cn/TCST26-1104.md#fic-1) · [Run 04 工况](gazebo-fr3-hfs-hybrid-run04-friction.md)

法向力参考 $f_d$ 的平台值为 3 N，加压与卸载斜坡各为 0.100 s。标量力读数 $f_m$ 为去皮后的基座 Z 向外力估计。图中 $F_1$ 和 $F_2$ 为任务空间指令 $F$ 的两个分量。遥测显示 $u_f=f_d$，因此 $F_2=-u_f$。

| 指标 | 实机结果 |
| --- | ---: |
| 切向参考与实测行程 | 100 mm 与 98.2 mm |
| $e_{p,1}$ 的 RMSE 与 40 s 终值 | 1.54 mm 与 +1.75 mm |
| $\dot e_{p,1}$ 的 RMSE | 1.41 mm/s |
| 滑动段 $f_m$ 的均值与标准差 | 2.73 N 与 0.372 N |
| 滑动段 $e_f$ 的 RMSE | 0.462 N |
| 滑动段反算切向力 $\widehat F_{t,x}$、$\widehat F_{t,y}$ 与 $\|\widehat F_t\|$ 的均值 | −1.23 N、−0.285 N、1.28 N |
| 第一秒 $f_m$ 的峰值 | 9.76 N，出现在 0.260 s |
| 第 2、4 关节最大行程 | 0.265 rad 与 0.303 rad |

图中时间以力参考开始爬升为零点。切向位移 $\Delta p_1$ 与 $\Delta p_{d,1}$ 同以 $p_{d,1}(0)$ 为原点，法向位移 $\Delta p_2$ 以 $p_2(0)$ 为原点。误差定义为 $e_{p,1}=p_{d,1}-p_1$ 与 $e_f=f_d-f_m$。运动跟踪指标采用 0–40 s，力统计采用 5–35 s 的滑动窗口。控制器在 41.1 s 进入 `complete`，随后七轴力矩指令 $\tau$ 归零。

### 4.1 跟踪结果

总图沿用仿真的 4×2 面板顺序。第 (2,2) 格取法向位移参考 $\Delta p_{d,2}=0$，即以力参考开始爬升时的位置为参考，得到 $e_{p,2}=-\Delta p_2$。第 (3,2) 格显示已知台面角 $\theta=0^\circ$。第 (4,1) 格绘制反算切向力的基座 X、Y 分量，第 (4,2) 格绘制幅值 $\|\widehat F_t\|$。

反算使用带 Franka Hand 和固定球头的 HFS 动力学模型，以及录包中七轴的 $q,\dot q,\tau_m$。将关节状态重采样至约 30 Hz，对 $\dot q$ 做 3 Hz 低通后求 $\ddot q$。从逆动力学力矩残差 $M(q)\ddot q+C(q,\dot q)\dot q+G(q)-\tau_m$ 中减去接触前 −0.390 至 −0.020 s 的逐轴中位数，再做 3 Hz 低通。以球底为接触点 $C$，用 $J_C^T\widehat F_e$ 对七轴残差做最小二乘拟合。水平台面上的两个切向分量取 $\widehat F_e$ 的基座 X、Y 分量。该估计的幅值取决于带载模型和力矩偏置标定。[带工具模型](../../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs.urdf.xacro)

![Run 04 全信息实机基线跟踪结果](../../figures/gazebo-fr3-hfs-iac1e2/run04-hardware/tracking-summary.png)

![Run 04 任务空间力指令](../../figures/gazebo-fr3-hfs-iac1e2/run04-hardware/task-force.png)

[跟踪结果 PDF](../../figures/gazebo-fr3-hfs-iac1e2/run04-hardware/tracking-summary.pdf) · [位置与速度 PDF](../../figures/gazebo-fr3-hfs-iac1e2/run04-hardware/tracking.pdf) · [法向力反馈与参考 PDF](../../figures/gazebo-fr3-hfs-iac1e2/run04-hardware/force.pdf) · [任务空间力指令 PDF](../../figures/gazebo-fr3-hfs-iac1e2/run04-hardware/task-force.pdf) · [关节运动 PDF](../../figures/gazebo-fr3-hfs-iac1e2/run04-hardware/joints.pdf) · [关节力矩指令与测量 PDF](../../figures/gazebo-fr3-hfs-iac1e2/run04-hardware/effort.pdf)

从工作区根目录读取原始录包并生成图表。

```bash
source scripts/simulation_env.sh
python3 scripts/gazebo_fr3_hfs_run04_report.py results/hfs-run04-hardware-baseline
```

[实机录包](../../../data/hybrid_run_04_0/hybrid_run_04_0.mcap) · [反算切向力 CSV](../../../results/hfs-run04-hardware-baseline/tangential_force_estimate.csv) · [验证指标](../../../results/hfs-run04-hardware-baseline/validation.json) · [分析脚本](../../../scripts/gazebo_fr3_hfs_run04_report.py)

## 5 仿真基线

### 5.1 自适应增益 0.001

将编译后的控制器用于五组 HFS 构型和不同方向的主动关节速度，与独立公式计算对照。关节力矩的最大差为 $6.04\times10^{-14}$ N·m，估计器更新率的最大差为 $9.61\times10^{-16}$ rad/s。[公式核对记录](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/formula_check.txt)

无界面 Gazebo 仿真在激活后 0.364 s 确认接触，并在 40.4 s 进入 `complete`。七个关节力矩指令均降至零。确认接触后的压缩指令逐样本符合未饱和的直接力反馈公式。

| 指标 | 仿真结果 |
| --- | ---: |
| X 向参考与实测行程 | 80 mm 与 81.4 mm |
| $e_{p,1}$ 的 RMSE 与终值 | 1.39 mm 与 −1.41 mm |
| X 与 Z 向速度均方根误差 | 0.206 mm/s 与 0.00428 mm/s |
| 有效倾角 | 从 5° 降至 4.45° |
| 稳定段法向反力均值与相对 3 N 的均方根误差 | 2.91 N 与 0.0947 N |
| 确认接触后的最小法向反力 | 2.88 N |
| 初触峰值 | 11.5 N，出现在 0.332 s |
| 第 2、4 关节最大行程 | 0.200 rad 与 0.250 rad |

力峰出现在 IAC1E2 开始跟踪前的接触建立阶段。稳定段力统计从确认接触 0.5 s 后开始。使用时间戳偏移的中位数对齐控制器和 Gazebo，完成前的最大剩余对齐偏差为 0.300 ms。

#### 5.1.1 跟踪结果

![跟踪结果](../../figures/gazebo-fr3-hfs-iac1e2/mu0-gamma001/tracking-summary.png)

[位置与速度 PDF](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/figures/tracking.pdf) · [接触力与任务空间指令 PDF](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/figures/force-and-wrench.pdf) · [估计器 PDF](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/figures/adaptation.pdf) · [关节运动 PDF](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/figures/joints.pdf) · [关节力矩 PDF](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/figures/effort.pdf)

[验证指标](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/validation.json) · [ROS bag](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/bag/metadata.yaml) · [控制器遥测](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/iac1e2_tracking.csv) · [接触日志](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1/contact.csv) · [分析脚本](../../../scripts/gazebo_fr3_hfs_iac1e2_report.py)

### 5.2 自适应增益 0.04 对照

对照沿用 80 mm 参考、40 s 接触运行时间、5° 有效角初值和 3 N 力目标。按基线约 2.91 N 的反力和理想小角度方程 $\dot z\simeq-\gamma fz$（$z=\bar\theta-\theta$）估算，40 s 内达到 0.1° 所需增益约为 0.0337。本次取 $\gamma=0.04$。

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
| $e_{p,1}$ 的终值 | −1.41 mm | −0.0142 mm |
| Z 向位置均方根误差 | 0.535 µm | 0.610 µm |
| 法向反力相对 3 N 的均方根误差 | 0.0947 N | 0.0310 N |
| 最后一秒的平均法向反力 | 2.91 N | 3.00 N |

增益提高后，X 向位置均方根误差降低 67.8%，法向力均方根误差降低 67.2%。Z 向位置均方根误差增加 0.0744 µm，与反力接近 3 N 时柔顺接触产生的额外压缩量同量级。两次运行的初触力峰值均为 11.5 N，出现在倾角自适应开始前。

以下跟踪图对应 $\gamma=0.04$ 的运行。

#### 5.2.1 跟踪结果

![跟踪结果](../../figures/gazebo-fr3-hfs-iac1e2/mu0-gamma004/tracking-summary.png)

[对照曲线](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-gamma004/figures/gain-comparison.pdf) · [对照指标](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-gamma004/gain_comparison.json) · [高增益验证指标](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-gamma004/validation.json) · [ROS bag](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-gamma004/bag/metadata.yaml)

## 6 滑动摩擦力仿真

### 6.1 滑动摩擦基线

#### 6.1.1 自适应增益 0.001

滑动摩擦基线采用 $\mu=0.4$ 和 $\gamma=0.001$。无界面运行在激活后 40.4 s 进入 `complete`，七轴力矩指令随后归零。确认接触期间最小法向反力为 2.99 N，累计滑动 31.7 s，切向力采样值均在库仑摩擦上限以内。建立接触时法向反力峰值为 11.0 N。

| 信号 | 测量结果 |
| --- | ---: |
| X 向参考行程与实际行程 | 80 mm 和 74.2 mm |
| $e_{p,1}$ 的 RMSE 与终值 | 5.23 mm 和 +5.82 mm |
| X 和 Z 向速度 RMSE | 0.367 mm/s 和 0.00359 mm/s |
| 法向反力均值及相对 3 N 的 RMSE | 3.22 N 和 0.229 N |
| 力反馈幅值均值 | 3.42 N |
| 滑动时 X 向摩擦力中位数 | −1.30 N |
| 初始和终点有效角度 | 5° 和 6.85° |

运动和力反馈统计使用确认接触时段。法向反力均值与 RMSE 从确认接触后 0.5 s 开始计算。图中时间以控制器激活为零点，正 X 为参考运动方向。

##### 6.1.1.1 跟踪结果

终点 $e_{p,1}=+5.82\,\mathrm{mm}$，表示切向行程还差 5.82 mm。

![跟踪结果](../../figures/gazebo-fr3-hfs-iac1-friction/tracking-summary.png)

控制器反馈 $f_m$ 为去皮后的 X/Z 力估计幅值，确认接触期间的参考值 $f_d$ 为 3 N。力误差为 $e_f=f_d-f_m$，压紧指令为 $u_f=f_d+k_f e_f$。力与控制输入的合图还给出物理法向反力 $f$ 和笛卡尔力指令分量 $F_1$、$F_2$。

有效估计 $\bar\theta=\hat\theta+\beta$ 由内部状态 $\hat\theta$ 和 IAC1E2 动量修正 $\beta=-\gamma T_c^T\Lambda\dot p$ 组成。台面角度为 $\theta=0^\circ$。

[位置与速度](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction/figures/tracking.pdf) · [接触力与任务空间控制输入](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction/figures/force-and-wrench.pdf) · [自适应参数](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction/figures/adaptation.pdf) · [关节位置与速度](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction/figures/joints.pdf) · [关节力矩](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction/figures/effort.pdf)

[验证指标](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction/validation.json) · [接触 CSV](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction/contact.csv) · [控制器 CSV](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction/iac1e2_tracking.csv) · [ROS 录包](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction/bag/metadata.yaml)

#### 6.1.2 自适应增益 0.4

本次运行将基线增益 $\gamma=0.001$ 改为 $\gamma=0.4$。两次运行均使用 $\mu=0.4$、同一 HFS 模型和初始姿态、40 s 内移动 80 mm 的参考轨迹，以及 $f_d=3\,\mathrm{N}$。核对解析后的控制器配置，差异仅为自适应增益。[配置核对](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-gamma04/configuration_check.json)

控制器激活后 40.4 s 进入 `complete`，七轴力矩指令随后归零。确认接触期间最小法向反力为 2.80 N，累计滑动 34.0 s，切向力在库仑上限以内。建立接触时的法向反力峰值为 11.5 N。

| 信号 | 测量结果 |
| --- | ---: |
| X 向参考行程与实际行程 | 80 mm 和 79.9 mm |
| $e_{p,1}$ 的 RMSE 与终值 | 0.383 mm 和 +0.0508 mm |
| $e_{p,2}$ 的 RMSE | 0.421 µm |
| X 和 Z 向速度 RMSE | 0.210 mm/s 和 0.00498 mm/s |
| 法向反力 $f$ 的均值及相对 3 N 的 RMSE | 2.83 N 和 0.184 N |
| 力反馈 $f_m$ 的均值及相对 $f_d$ 的 RMSE | 3.02 N 和 0.0525 N |
| 滑动时 X 向摩擦力中位数 | −1.12 N |
| 初始和终点有效估计 $\bar\theta$ | 5.00° 和 22.0° |

与基线相比，切向位置 RMSE 降低 92.7%，力反馈 RMSE 降低 88.4%。终点的有效估计比基线更偏离水平台面角度 $\theta=0^\circ$。

##### 6.1.2.1 跟踪结果

![跟踪结果](../../figures/gazebo-fr3-hfs-iac1-friction-gamma04/tracking-summary.png)

[跟踪结果 PDF](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-gamma04/figures/tracking-summary.pdf)

[位置与速度](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-gamma04/figures/tracking.pdf) · [接触力与任务空间控制输入](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-gamma04/figures/force-and-wrench.pdf) · [关节位置与速度](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-gamma04/figures/joints.pdf) · [关节力矩](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-gamma04/figures/effort.pdf)

[验证指标](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-gamma04/validation.json) · [接触 CSV](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-gamma04/contact.csv) · [控制器 CSV](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-gamma04/iac1e2_tracking.csv) · [ROS 录包](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-gamma04/bag/metadata.yaml)

### 6.2 竖直工具轴

两组均采用 $\mu=0.4$、$\gamma=0.4$ 和同一对准初态。力反馈分别采用幅值 $f_m=\sqrt{\hat F_x^2+\hat F_z^2}$ 和有符号的法向分量 $f_m=\hat F_z$，其中 $\hat F$ 表示去零后的基座力估计。所选标量同时用于压紧指令 $u_f$ 和 IAC1E2 估计器。取台面对球头的向上反力为正。

基座坐标系中的工具轴目标为 $a_d=[0\;0\;-1]^T$，即水平台面的朝下法向。腕部几何解算将这一固定方向转换为随姿态变化的第 6 关节参考角 $q_{6,d}$。第 5 关节将第 6 关节轴调整至与台面平行，第 6 关节将工具轴转向 $a_d$。令 $a_6^\ast$ 为对准后的第 6 关节轴，$\widetilde a$ 为预计转动第 5 关节后的工具轴，二者均在基座坐标系中表示。第 6 关节参考角为

$$
q_{6,d}=q_6+\operatorname{atan2}\!\left((a_6^\ast)^T(\widetilde a\times a_d),\,\widetilde a^T a_d\right).
$$

两关节沿用原腕部 PD 增益和角速度前馈。IAC1E2 继续使用两关节约化模型，通过第 2、4 关节控制球心。工况沿用已有的 HFS 对准初态及对应台高，初始球底间隙约为 0.100 mm。[腕部控制实现](../../../src/fr3_joint_controller/src/cartesian_force_controller.cpp) · [对准初态](../../../src/fr3_hmfc/config/gazebo-fr3-hfs/fr3_hfs_vertical_initial.json)

#### 6.2.1 X/Z 幅值反馈

以下命令运行幅值反馈工况，跟踪完成后 Gazebo 继续显示。录包时传入 `gui:=false auto_activate:=false`，并按前文步骤录制。

```bash
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-hybrid-iac1-hfs.launch.py case:=friction wrist:=vertical \
  force_feedback:=magnitude adaptation_gamma:=0.4 gui:=true \
  output_dir:="$PWD/results/iac1e2-hfs-vertical-gui"
```

首次运行在 33.4 s 达到第 4 关节的 0.30 rad 行程限值。沿 80 mm 参考轨迹求解竖直工具轴的逆运动学，第 4 关节需运动 0.315 rad，位置处于 URDF 规定范围内。完整运行将本腕部模式下参与运动的关节行程限值设为 0.33 rad。[运动学及配置核对](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-full/wrist_configuration_check.json) · [首次运行录包](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04/bag/metadata.yaml)

复测在激活后 40.4 s 进入 `complete`，七轴力矩指令随后归零。第 4 关节实测行程为 0.321 rad。跟踪期间持续接触，累计滑动 33.9 s，最小法向反力为 2.23 N。

工具轴几何倾角 $\alpha$ 是实测工具轴与 $a_d$ 的夹角，由录包的七轴关节角和生成的 URDF 重建。滑动期统计取接触日志中滑动时间大于零的区间内的关节样本。第 6 关节参考 $q_{6,d}$ 来自控制器遥测。

| 信号 | 测量结果 |
| --- | ---: |
| 滑动期工具轴倾角 $\alpha$ 的最大值和 RMS | 0.0349° 和 0.0337° |
| 确认接触后的跟踪期间最大工具轴倾角 | 0.0705° |
| 第 6 关节相对 $q_{6,d}$ 的跟踪 RMSE | 0.0374° |
| X 向参考行程与实际行程 | 80 mm 和 79.9 mm |
| $e_{p,1}$ 的 RMSE 与终值 | 0.742 mm 和 +0.0802 mm |
| $e_{p,2}$ 的 RMSE | 0.929 µm |
| 法向反力 $f$ 的均值及相对 3 N 的 RMSE | 2.85 N 和 0.169 N |
| 力反馈 $f_m$ 的均值及相对 $f_d$ 的 RMSE | 3.04 N 和 0.0600 N |
| 终点有效估计 $\bar\theta$ | 22.0° |

![工具轴倾角和第 6 关节参考跟踪](../../figures/gazebo-fr3-hfs-iac1e2/mu04-gamma04-vertical/vertical-wrist.png)

![竖直工具轴工况的跟踪结果](../../figures/gazebo-fr3-hfs-iac1e2/mu04-gamma04-vertical/tracking-summary.png)

[腕部曲线 PDF](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-full/figures/vertical-wrist.pdf) · [跟踪结果 PDF](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-full/figures/tracking-summary.pdf) · [位置与速度 PDF](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-full/figures/tracking.pdf) · [接触力与任务空间指令 PDF](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-full/figures/force-and-wrench.pdf) · [关节位置与速度 PDF](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-full/figures/joints.pdf) · [关节力矩 PDF](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-full/figures/effort.pdf)

[验证指标](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-full/validation.json) · [接触 CSV](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-full/contact.csv) · [控制器 CSV](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-full/iac1e2_tracking.csv) · [ROS 录包](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-full/bag/metadata.yaml)

#### 6.2.2 基座 Z 向反馈

设置 `force_feedback:=base-z` 后，控制器使用去零后的基座 Z 向力估计，同时用于 $u_f$ 和参数更新。复测时用以下命令启动，再按前文流程录包。

```bash
source scripts/simulation_env.sh
out="$PWD/results/iac1e2-hfs-vertical-base-z-repeat"
ros2 launch fr3_hmfc cartesian-hybrid-iac1-hfs.launch.py case:=friction wrist:=vertical \
  force_feedback:=base-z adaptation_gamma:=0.4 gui:=false auto_activate:=false output_dir:="$out"
```

录包结束后，分析新录包，并与已处理的幅值反馈结果生成对照。

```bash
python3 scripts/gazebo_fr3_hfs_iac1e2_report.py "$out" \
  --feedback-baseline "$PWD/results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-full"
```

运行在激活后 40.4 s 进入 `complete`。跟踪期间持续接触，累计滑动 33.9 s，完成后七轴力矩指令归零。滑动期间工具轴最大倾角为 0.0358°，第 6 关节跟踪 RMSE 为 0.0377°。X 向实测行程为 80.9 mm，切向位置 RMSE 为 0.480 mm，终点误差 $e_{p,1}=-0.851\,\mathrm{mm}$。

![基座 Z 向力反馈工况的跟踪结果](../../figures/gazebo-fr3-hfs-iac1e2/mu04-gamma04-vertical-base-z/tracking-summary.png)

![基座 Z 向反馈下的工具轴倾角与第 6 关节参考跟踪](../../figures/gazebo-fr3-hfs-iac1e2/mu04-gamma04-vertical-base-z/vertical-wrist.png)

[跟踪结果 PDF](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-base-z/figures/tracking-summary.pdf) · [腕部曲线 PDF](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-base-z/figures/vertical-wrist.pdf) · [位置与速度 PDF](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-base-z/figures/tracking.pdf) · [接触力与任务空间指令 PDF](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-base-z/figures/force-and-wrench.pdf) · [关节位置与速度 PDF](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-base-z/figures/joints.pdf) · [关节力矩 PDF](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-base-z/figures/effort.pdf)

[验证指标](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-base-z/validation.json) · [接触 CSV](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-base-z/contact.csv) · [控制器 CSV](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-base-z/iac1e2_tracking.csv) · [ROS 录包](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-base-z/bag/metadata.yaml)

#### 6.2.3 法向力与参数估计对照

将输出路径归一化后，两组生成的机器人和场景模型一致，控制器配置仅力反馈模式不同。对照图以首个确认接触的样本为时间零点。稳定段法向力从该样本后 0.5 s 开始统计，力反馈与角度 RMSE 使用整个确认接触后的跟踪时段。

| 指标 | X/Z 幅值反馈 | 基座 Z 向反馈 |
| --- | ---: | ---: |
| 稳定段真实法向反力 $f$ 均值 | 2.85 N | 2.87 N |
| 稳定段 $f$ 相对 $f_d=3\,\mathrm{N}$ 的 RMSE | 0.169 N | 0.143 N |
| 末 1 s 的 $f$ 均值 | 2.80 N | 2.83 N |
| 力反馈 $f_m$ 相对 $f_d$ 的 RMSE | 0.0600 N | 0.146 N |
| 终点有效估计 $\bar\theta$ | 22.0° | 23.8° |
| $\bar\theta-\theta$ 的 RMSE | 20.4° | 22.0° |

改用基座 Z 向反馈后，真实法向力的 RMSE 降低 15.3%。反馈曲线也更接近真实法向反力，反映了法向力仍低于 3 N 的差值。有效角度终值距真实台面角度 $\theta=0^\circ$ 的偏差增大了 1.80°。

![真实法向反力、控制器反馈与有效角度估计的配对对照](../../figures/gazebo-fr3-hfs-iac1e2/mu04-gamma04-vertical-base-z/force-feedback-comparison.png)

[对照图 PDF](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-base-z/figures/force-feedback-comparison.pdf) · [对照指标](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-base-z/force_feedback_comparison.json)

### 6.3 腕部保持摩擦补偿

两组使用第 6.1.2 节 $\gamma=0.4$ 滑动摩擦基线的七关节初态和台高，初始球面间隙为 0.100 mm。从控制器激活起，第 5、6 关节保持初始关节角。台面为水平面，沿用 $\mu=0.4$、80 mm / 40 s 轨迹、3 N 力参考及 0.30 rad 主动关节行程限制。两组均用解析 X/Z 合力幅值 $f_m=\sqrt{F_x^2+F_z^2}$，12 N 保护检查这个反馈值。真实几何组使用水平台面的法向和切向，估计几何组使用上一控制周期的 IAC1E2 有效角度 $\bar\theta$。

两组采用同一离散补偿律。令 $k$ 为控制周期下标，$\vartheta_k$ 为本周期采用的补偿几何角，$T_k$ 和 $n_k$ 分别为基座 X/Z 平面内的单位切向和法向。

$$
\vartheta_k=
\begin{cases}
0, & \text{真实几何},\\
\bar\theta_{k-1}, & \text{估计几何},
\end{cases}
\qquad
T_k=\begin{bmatrix}\cos\vartheta_k\\\sin\vartheta_k\end{bmatrix},
\qquad
n_k=\begin{bmatrix}-\sin\vartheta_k\\\cos\vartheta_k\end{bmatrix}.
$$

令 $r=12.5\,\mathrm{mm}$ 为球头半径，即从球心到球面接触点的距离。补偿使用的接触点在 X/Z 平面内为 $p-rn_k$。令 $J$ 为球心的 X/Z 平移雅可比，$J_{\omega_y}$ 为基座 Y 向角速度雅可比行，使得 $\omega_y=J_{\omega_y}\dot q$。接触点的切向速度和用于库仑限幅的法向力为

$$
J_{C,t,k}=T_k^T J-rJ_{\omega_y},\qquad
v_{C,t,k}=J_{C,t,k}\dot q=T_k^T\dot p-r\omega_y,\qquad
\widehat f_{n,k}=\max\!\left(0,n_k^T[F_x\;F_z]^T\right).
$$

令 $\widehat F_{t,k}$ 为沿 $T_k$ 的有符号摩擦力预测，$k_t$ 为切向刚度，$\Delta t$ 为控制周期。控制器激活时将预测值置零。每次更新先把上一周期的预测投影到本周期切向，再积分切向弹性力并按库仑上限限幅。

$$
\widehat F_{t,k}=\operatorname{clip}\!\left(
  \widehat F_{t,k-1}T_k^T T_{k-1}-k_t\Delta t\,v_{C,t,k},
  -\mu\widehat f_{n,k},\,\mu\widehat f_{n,k}
\right).
$$

下标 $a$ 选取第 2、4 关节。将补偿项 $F_{\mathrm{comp},k}$ 加到第 2.1 节的任务空间指令 $F$，对应关节附加力矩 $\tau_{\mathrm{comp},a,k}$。

$$
F_{\mathrm{comp},k}=-J_a^{-T} J_{C,t,a,k}^T\widehat F_{t,k},
\qquad
\tau_{\mathrm{comp},a,k}=J_a^T F_{\mathrm{comp},k}
=-J_{C,t,a,k}^T\widehat F_{t,k}.
$$

真实几何组满足 $v_{C,t,k}=\dot p_1-r\omega_y$、$\widehat f_{n,k}=F_z$ 和 $T_k^T T_{k-1}=1$。估计几何组用 $\bar\theta_{k-1}$ 计算切向、法向和接触点。两组的压紧指令和参数更新均使用真实合力幅值 $f_m=f=\sqrt{F_x^2+F_z^2}$。 [IAC1E2 控制器](../../../src/fr3_joint_controller/src/cartesian_force_controller.cpp)

以下命令启动真实几何组，按第 3 节录包和分析。估计几何组使用 `friction_compensation:=estimated` 和新的输出目录。

```bash
source scripts/simulation_env.sh
out="$PWD/results/iac1e2-hfs-hold-compensated-repeat"
ros2 launch fr3_hmfc cartesian-hybrid-iac1-hfs.launch.py case:=friction wrist:=hold \
  friction_compensation:=true adaptation_gamma:=0.4 \
  gui:=false auto_activate:=false output_dir:="$out"
```

先对两组分别短跑验证建触，再录制完整轨迹。生成的 URDF 和世界配置与摩擦基线一致，解析后的控制器配置仅增加补偿参数。两组约在激活后 0.384 s 确认接触，随后持续接触到主动停机。触台物理法向力峰值均为 11.5 N，12 N 合力保护均未触发。 [真实几何建触核对](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-hold-gamma04-compensated-contact-check/matched_start_check.json) · [估计几何建触核对](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-hold-gamma04-compensated-estimated-contact-check/matched_start_check.json)

两组在 40.4 s 完成跟踪并保持接触，随后七轴力矩指令归零。逐样本核对确认，$f_m$ 等于解析 X/Z 合力幅值，补偿力在相应库仑上限以内。

| 指标 | 真实几何 | 估计几何 |
| --- | ---: | ---: |
| X 向实际行程 | 80.0 mm | 80.0 mm |
| 累计滑动时间 | 36.3 s | 36.3 s |
| 滑动期间工具轴相对基座 $-Z$ 的最大倾角 | 5.62° | 5.62° |
| 切向位置 RMSE | 0.0895 mm | 0.0892 mm |
| 合力幅值反馈 $f_m$ 相对 $f_d$ 的 RMSE | 0.108 N | 0.107 N |
| 稳定段真实法向反力 $F_z$ 均值 | 2.89 N | 2.89 N |
| 稳定段 $F_z$ 相对 3 N 的 RMSE | 0.110 N | 0.110 N |
| X 向剩余力 RMS | $3.95\times10^{-4}$ N | $9.34\times10^{-4}$ N |
| 有效角度终值 | 0.00313° | 0.00272° |
| 有效角度进入并保持在真实角度 0.1° 以内的时间 | 3.37 s | 3.84 s |

角度误差带时间从首个确认接触样本起算。X 向剩余力为实际 X 向接触力与补偿力在基座 X 方向投影之和。两组的第 4 关节最大行程均为 0.251 rad。估计几何组比真实几何组晚 0.465 s 进入角度误差带，X 向剩余力较大。两组有效角度终值的绝对误差均小于 0.01°。第 6.1.2 节的无补偿基线使用经滤波并去零的估计合力幅值，这里使用解析合力幅值。与该基线比较时，力反馈来源和摩擦补偿同时变化。

#### 6.3.1 真实几何

![腕部保持和真实几何补偿下的 IAC1E2 跟踪结果](../../figures/gazebo-fr3-hfs-iac1e2/mu04-gamma04-hold-true-geometry/tracking-summary.png)

![真实几何的摩擦补偿力和 X 向剩余力](../../figures/gazebo-fr3-hfs-iac1e2/mu04-gamma04-hold-true-geometry/friction-compensation.png)

![真实几何组的工具轴倾角和第 6 关节位置](../../figures/gazebo-fr3-hfs-iac1e2/mu04-gamma04-hold-true-geometry/held-wrist.png)

[曲线 PDF](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-hold-gamma04-compensated-full/figures/) · [验证指标](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-hold-gamma04-compensated-full/validation.json) · [接触 CSV](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-hold-gamma04-compensated-full/contact.csv) · [控制器 CSV](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-hold-gamma04-compensated-full/iac1e2_tracking.csv) · [ROS 录包](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-hold-gamma04-compensated-full/bag/metadata.yaml)

#### 6.3.2 估计几何

![腕部保持和估计几何补偿下的 IAC1E2 跟踪结果](../../figures/gazebo-fr3-hfs-iac1e2/mu04-gamma04-hold-estimated-geometry/tracking-summary.png)

![估计几何的摩擦补偿力和 X 向剩余力](../../figures/gazebo-fr3-hfs-iac1e2/mu04-gamma04-hold-estimated-geometry/friction-compensation.png)

![估计几何组的工具轴倾角和第 6 关节位置](../../figures/gazebo-fr3-hfs-iac1e2/mu04-gamma04-hold-estimated-geometry/held-wrist.png)

[曲线 PDF](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-hold-gamma04-compensated-estimated-full/figures/) · [验证指标](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-hold-gamma04-compensated-estimated-full/validation.json) · [接触 CSV](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-hold-gamma04-compensated-estimated-full/contact.csv) · [控制器 CSV](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-hold-gamma04-compensated-estimated-full/iac1e2_tracking.csv) · [ROS 录包](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-hold-gamma04-compensated-estimated-full/bag/metadata.yaml)

### 6.4 竖直腕部摩擦补偿

本工况沿用竖直腕部、水平台面、$\mu=0.4$、$\gamma=0.4$ 和 80 mm 轨迹。解析接触插件通过 HFS 硬件接口提供基座坐标系中的接触力分量 $F_x,F_z$。本节用 $F_z$ 表示真实法向反力，用 $f=\sqrt{F_x^2+F_z^2}$ 表示真实平面合力幅值。压紧指令和参数更新均使用 $f_m=f$，因此 $f_d=3\,\mathrm{N}$ 是平面合力幅值参考。

补偿器预测 X 向摩擦力。记 $J_{C,x}$ 为球面接触点雅可比的 X 行，$r=12.5\,\mathrm{mm}$ 为球头半径，即从球心到球面接触点的距离。接触点的 X 向速度为 $v_{C,x}=\dot p_1-r\omega_y$。每个控制周期更新切向弹性力，并按真实法向反力计算库仑限幅。

$$
\widehat F_{t,x}^{+}=\operatorname{clip}\left(
   \widehat F_{t,x}-k_t\Delta t\,v_{C,x},\,-\mu F_z,\,\mu F_z
\right).
$$

第 2、4 关节附加力矩 $-J_{C,x,a}^T\widehat F_{t,x}^{+}$，下标 $a$ 选取这两个主动关节。映射采用球面接触点，计入球心到台面的力臂。约化的参数更新式中，补偿指令与对应的预测外载项代数抵消，反馈标量仍为真实合力幅值。[接触插件](../../../src/fr3_hmfc/src/cartesian-fic1-sphere-contact.cpp) · [IAC1E2 控制器](../../../src/fr3_joint_controller/src/cartesian_force_controller.cpp)

#### 6.4.1 复现工况

使用以下命令与前文录包流程。设 `gui:=true` 可在跟踪完成后保留 Gazebo 窗口。

```bash
source scripts/simulation_env.sh
out="$PWD/results/iac1e2-hfs-friction-compensated-repeat"
ros2 launch fr3_hmfc cartesian-hybrid-iac1-hfs.launch.py case:=friction wrist:=vertical \
  friction_compensation:=true adaptation_gamma:=0.4 \
  gui:=false auto_activate:=false output_dir:="$out"
```

录包后执行 `python3 scripts/gazebo_fr3_hfs_iac1e2_report.py "$out"` 校验反馈并生成曲线。

#### 6.4.2 仿真结果

仿真在 40.4 s 进入 `complete`，七轴力矩指令随后归零。跟踪期间持续接触，累计滑动 36.2 s，最小法向反力为 2.76 N。滑动期间工具轴的最大倾角为 0.0348°。逐样本核对确认，$f_m$ 等于真实 X/Z 合力幅值，补偿幅值始终在 $\mu F_z$ 以内。

| 指标 | 测量结果 |
| --- | ---: |
| X 向实际行程与终点 $e_{p,1}$ | 80.0 mm 和 +0.0195 mm |
| 切向位置 RMSE | 0.481 mm |
| 力反馈 $f_m$ 的均值及相对 $f_d$ 的 RMSE | 3.11 N 和 0.118 N |
| 稳定段法向反力 $F_z$ 均值 | 2.90 N |
| 滑动时 X 向摩擦力中位数 | −1.16 N |
| X 向补偿力峰值 | 1.16 N |
| 跟踪期间 $F_{t,x}-\widehat F_{t,x}$ 的 RMS | $9.86\times10^{-5}$ N |
| 初始和终点有效角度 $\bar\theta$ | 4.97° 和 −0.00900° |
| 进入并保持在真实角度 0.1° 以内的时间 | 首个确认接触样本后 3.27 s |

未补偿的竖直腕部工况使用估计的 X/Z 合力幅值反馈，有效角度终值为 22.0°。本工况同时采用水平切向补偿和解析合力幅值反馈，有效角度终值接近真实台面角度 0°，而滑动期间实际摩擦力幅值仍约为 1.16 N。

![摩擦补偿工况的 IAC1E2 跟踪结果](../../figures/gazebo-fr3-hfs-iac1e2/mu04-gamma04-vertical-compensated/tracking-summary.png)

![X 向摩擦补偿和剩余切向力](../../figures/gazebo-fr3-hfs-iac1e2/mu04-gamma04-vertical-compensated/friction-compensation.png)

[跟踪结果 PDF](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated/figures/tracking-summary.pdf) · [摩擦补偿 PDF](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated/figures/friction-compensation.pdf) · [位置与速度 PDF](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated/figures/tracking.pdf) · [接触力与任务空间指令 PDF](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated/figures/force-and-wrench.pdf) · [腕部曲线 PDF](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated/figures/vertical-wrist.pdf) · [关节位置与速度 PDF](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated/figures/joints.pdf) · [关节力矩 PDF](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated/figures/effort.pdf)

[验证指标](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated/validation.json) · [接触 CSV](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated/contact.csv) · [控制器 CSV](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated/iac1e2_tracking.csv) · [ROS 录包](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated/bag/metadata.yaml)

#### 6.4.3 使用有效角度估计的摩擦补偿

本工况沿用竖直腕部、Gazebo 水平台面、$\mu=0.4$、$\gamma=0.4$ 和解析 X/Z 合力幅值反馈。补偿器使用上一控制周期的有效角度 $\bar\theta$。在基座 X/Z 平面内构造 $\bar T=(\cos\bar\theta,\sin\bar\theta)^T$ 和 $\bar n=(-\sin\bar\theta,\cos\bar\theta)^T$，估计接触点为 $p-r\bar n$。库仑上限使用投影后的法向力估计 $\widehat f_n=\max(0,\bar n^T[F_x\;F_z]^T)$。

接触点沿估计切向的速度为 $\bar T^T\dot p-r\omega_y$。每一步先把已有的切向弹性力投影到新切向，再积分黏着力并限幅至 $\pm\mu\widehat f_n$。补偿力矩按估计接触点计算。使用上一周期角度，可以先算出本周期补偿，再推进估计器。真实台面仍水平，腕部控制仍将工具轴对准基座 $-Z$。

复现时用以下命令启动，并按前文流程录包。设 `gui:=true` 可在跟踪完成后保留 Gazebo 窗口。

```bash
source scripts/simulation_env.sh
out="$PWD/results/iac1e2-hfs-estimated-friction-repeat"
ros2 launch fr3_hmfc cartesian-hybrid-iac1-hfs.launch.py case:=friction wrist:=vertical \
  friction_compensation:=estimated adaptation_gamma:=0.4 \
  gui:=false auto_activate:=false output_dir:="$out"
```

对录包目录运行同一个 IAC1E2 分析脚本。

仿真在 40.4 s 进入 `complete`，七轴力矩指令随后归零。球心移动 80.0 mm，累计滑动 36.2 s。与固定几何工况相比，机器人、场景和控制器配置的唯一差异是补偿几何的来源。逐样本核对确认，力反馈等于解析 X/Z 合力幅值，补偿力符合按估计法向计算的库仑上限。

| 指标 | 固定几何 | 估计几何 |
| --- | ---: | ---: |
| 有效角度终值 | −0.00900° | −0.00785° |
| 进入并保持在真实角度 0.1° 内的时间 | 3.27 s | 3.82 s |
| 剩余 X 向力 RMS | $9.86\times10^{-5}$ N | $8.02\times10^{-4}$ N |
| 切向位置 RMSE | 0.481 mm | 0.481 mm |
| 稳定段真实法向反力 $F_z$ 均值 | 2.90 N | 2.90 N |

角度误差带的时间从首个确认接触样本起算。剩余 X 向力为实际 X 向接触力与补偿力在基座 X 方向的投影之和。估计切向随角度转动，补偿力在基座 Z 方向的分量峰值为 0.0423 N。在这次水平台面试验中，使用估计几何后进入角度误差带的时间更长，两组的最终估计均在真实角度 0.01° 以内。

![采用估计几何补偿的 IAC1E2 跟踪结果](../../figures/gazebo-fr3-hfs-iac1e2/mu04-gamma04-vertical-compensated-estimated/tracking-summary.png)

![补偿力的基座 X 向投影和剩余 X 向力](../../figures/gazebo-fr3-hfs-iac1e2/mu04-gamma04-vertical-compensated-estimated/friction-compensation.png)

[跟踪结果 PDF](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated-estimated/figures/tracking-summary.pdf) · [摩擦补偿 PDF](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated-estimated/figures/friction-compensation.pdf) · [其他曲线](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated-estimated/figures/) · [验证指标](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated-estimated/validation.json) · [接触 CSV](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated-estimated/contact.csv) · [控制器 CSV](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated-estimated/iac1e2_tracking.csv) · [ROS 录包](../../../results/gazebo-fr3-hfs-cartesian-hybrid-iac1-friction-vertical-gamma04-compensated-estimated/bag/metadata.yaml)
