# AC2E2 的 FR3 内禀参考仿真

[English](../ac2e2-fr3.md) | [简体中文](ac2e2-fr3.md)

AC2E2 跟踪沿水平接触面的有符号位移，并调节法向反力。控制器使用标量参考及其导数、关节状态和标量测力。任务在基座 $x$–$z$ 平面内，角度由 $+x$ 转向 $+z$ 为正，正反力朝上。

## 快速开始

在已构建的任务工作树根目录启动切向灵敏度零点的小角误差试验。写完 8 s 日志后 Gazebo 窗口保持打开。每次运行请选择新的输出目录。

```bash
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-ac2e2-sphere.launch.py gui:=true \
    intrinsic_setpoint_m:=-0.06164 initial_angle_deg:=0.25 \
    output_dir:="$PWD/results/ac2e2_gui"
```

球心由初始接触锚点移至设定点。控制器在 5 s 时以 $+0.25^\circ$ 有效初角启动对应更新律。

在快速开始命令中使用 `intrinsic_setpoint_m:=0`、`initial_angle_deg:=-20` 和 `intrinsic_sector_deg:=20.5`，并更换输出目录，即可运行 $-20^\circ$ 工况。

在快速开始命令中使用 `intrinsic_setpoint_m:=-0.04`、`intrinsic_initial_position_error_m:=0.1`、`initial_angle_deg:=15`、`intrinsic_sector_deg:=30`、`duration_s:=16` 和新的输出目录，即可运行 $+15^\circ$ 与 100 mm 跟踪工况。

## 运行方式与工况

验证环境为 ROS 2 Jazzy、Gazebo Harmonic 8.15.0 和 libfranka 0.18.2。启动文件在 Gazebo 内启动解析接触插件及 ros2_control，桥接 `/clock`，并在机器人生成后激活关节状态广播器和控制器。

无界面运行器在完成标记写出后退出。批量命令独立运行本控制器，各工况使用各自的输出目录。默认物理步长为 50 µs，25 µs 复算保持相同的 1 ms 控制和日志周期。

```bash
python3 scripts/fic1_run.py --ac2e2 --intrinsic-setpoint-m=-0.06164 \
    --initial-angle-deg=0.25 --output results/ac2e2_example
python3 scripts/ac2e2_gazebo_matrix.py paired --prefix ac2e2/
```

| 工况 | 设置 |
| --- | --- |
| 标称保持与灵敏度试验 | 锚点保持、$G=0$ 两侧、$G\approx0$、$L_f\approx0$。使用正负 $0.25^\circ$，并在标称保持和两处零点复算正负 $0.125^\circ$。 |
| 已校准角与运动瞬态 | 启用时有效角为真值，切向实测速率取正负两种。在标称构型和力灵敏度零点分别运行两档步长。 |
| 大初始角误差 | 锚点保持 $x_d=0$，在 5 s 注入 $-20^\circ$，采用 $\pm20.5^\circ$ 先验，两档物理步长。 |
| 大位置误差跟踪 | 第 5 s 从 −140 mm 准备点切换至 −40 mm 目标，并以 $+15^\circ$ 开始自适应。记录至 16 s。 |
| 力反馈与测力 | 两处零点均考察 $k_f=0,1,2$、固定种子的 0.05 N 标准差噪声和 5 ms 附加延迟。两档步长均含同一噪声和延迟条件。 |

[工况配置](../../../src/fr3_hmfc/config/ac2e2-paired-cases.json) · [批量脚本](../../../scripts/ac2e2_gazebo_matrix.py) · [原始数据](../../../results/ac2e2_iac2e2/ac2e2/)

## 机器人与接触机制

| 项目 | 实现 |
| --- | --- |
| 机器人与工具 | 七轴 FR3 力矩控制。150 g 工具包含半径 20 mm 的球头，球心在法兰局部 $+z$ 方向距法兰 80 mm。 |
| 接触 | 平面高度为 200 mm。正压入时解析接触插件施加 $f=\max(0,k\delta-d\dot p_z)$，其中 $k=10^6$ N/m、$d=10^3$ N·s/m。场景为无摩擦接触，初始预载 9.98 N。 |
| 任务与姿态 | 按七轴动力学映射球心 $x,z$ 加速度和五个姿态加速度。姿态环保留关节 1、3、5、6、7 的初始设定。 |
| 接口 | 由 ros2_control 提供状态和关节力矩接口。`Fic1Hardware` 从带工具模型的力估计取得标量 $f_m$，使用共同的 5 Hz 滤波。压力测试将噪声加到滤波后的估计值，再施加附加采样延迟。Gazebo 接触插件记录实际反力和接触点切向滑移距离。 |

[球形工具与后端](sphere-tool.md) · [场景参数](../../../src/fr3_hmfc/config/cartesian-fic1-contact.yaml)

## 接口与控制律

启动时的球心为固定锚点 $p_0$。用平滑标量轨迹到达指定设定点，启用时刻为 $t_a=5$ s。准备阶段采用 FIC2。已校准角的测试在启用前用 400 ms 的有符号参考过渡产生实际切向速度。

定义 $T(\theta)=(\cos\theta,\sin\theta)^\mathsf T$、$n(\theta)=(-\sin\theta,\cos\theta)^\mathsf T$。两法共用

$$
b_d=\ddot x_d+k_v\dot x_d+k_px_d,\qquad
u_p=T(\theta_g)b_d-k_v\dot p-k_p(p-p_0),\qquad
u_f=f_d+k_f(f_d-f_m).
$$

关节力矩中包含力控制输入 $-J_{xz}^\mathsf T n(\theta_g)u_f$。角状态为 $\hat\theta_A$。取 $k_p=\lambda\nu$、$k_v=\lambda+\nu$，扇区内部更新为 $\dot{\hat\theta}_A=\gamma_A(u_f/f_d)[\dot x_d+\lambda x_d-T(\hat\theta_A)^\mathsf T(\dot p+\lambda(p-p_0))]$。离散投影将角度限制在先验区间。配对试验还使用相同的运动及施力律运行力梯度和 $G$ 加权更新。

## 参数、构建与生效

默认取 $k_p=100$、$k_v=22$、$f_d=10$ N、$k_f=2$，先验区间为 $\pm3^\circ$。标称保持标定后冻结增益。首秒将运动与施力指令平滑切换至控制律。启动参数在新进程生效。修改 C++ 实现后须重建 `fr3_hmfc`。

```bash
./scripts/build.sh
source scripts/simulation_env.sh
```

[启动入口](../../../src/fr3_hmfc/launch/cartesian-ac2e2-sphere.launch.py) · [共用配置](../../../src/fr3_hmfc/config/cartesian-intrinsic-sphere.yaml) · [控制器实现](../../../src/fr3_hmfc/src/cartesian-fic1-contact-controller.cpp)

## 验证与结果

验证脚本检查仿真时序、数据完整性、初始有效角、参考转换、施力关系和 $\theta_g=\hat\theta+\beta$。启动段、完整闭环段和启用后分别统计实际反力极值、失接触、限幅、角误差和累计滑移。绘图脚本在各工况目录写入矢量图。配对报告给出灵敏度实测、与 FIC2 的差异和半步长差异。

下图为标称构型的正初始速度工况。竖直点线标记启动混合结束，竖直虚线标记估计器启用。力矩图包含后端重力补偿。

![位置、速度、反力、加速度、角度、力矩与关节状态](../../figures/ac2e2_iac2e2/ac2e2_signals.png)

[矢量图](../../figures/ac2e2_iac2e2/ac2e2_signals.pdf) · [配对结果](ac2e2-iac2e2-comparison.md) · [验证脚本](../../../scripts/ac2e2_gazebo_report.py) · [绘图脚本](../../../scripts/ac2e2_gazebo_plot.py)

[−20° 工况完整波形](../../../results/ac2e2_iac2e2/ac2e2/angle/nominal/-20/5e-05/ac2e2_signals.pdf)

[15° 与 100 mm 工况完整波形](../../../results/ac2e2_iac2e2/ac2e2/tracking/15deg_100mm/5e-05/ac2e2_signals.pdf)
