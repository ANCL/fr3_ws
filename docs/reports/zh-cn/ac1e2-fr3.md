# AC1E2 FR3 球头接触仿真

[English](../ac1e2-fr3.md) | [简体中文](ac1e2-fr3.md)

AC1E2 用笛卡尔运动误差更新水平面的法向估计，同时跟踪 36 s 轨迹和 10 N 法向力。两个工况均从 100 mm 切向跟踪误差出发，有效法向误差分别为 0° 和 −20°。[配对比较报告](ac1e2-iac1e2-comparison.md)

## 快速开始

在已构建的工作区中分别运行下列两个工况。控制器完成 36 s 记录后 Gazebo 窗口保持打开。按 Ctrl+C 停止当前仿真后再复用其 ROS 域，每次选用新的输出目录。

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-ac1e2-sphere.launch.py gui:=true initial_angle_deg:=0 output_dir:="$PWD/results/ac1e2_0deg_gui"
# 停止上一工况后再运行。
ros2 launch fr3_hmfc cartesian-ac1e2-sphere.launch.py gui:=true initial_angle_deg:=-20 output_dir:="$PWD/results/ac1e2_20deg_gui"
```

## 运行方式

批处理脚本在 ROS 2 Jazzy 下启动独立的 Gazebo Harmonic 无界面会话，激活控制器，并在记录完成后关闭进程。半步长复算使用 `--physics-step 0.000025` 和新的输出目录。

```bash
python3 scripts/fic1_run.py --ac1e2 --initial-angle-deg 0 --output results/ac1e2_0deg_repeat
python3 scripts/fic1_run.py --ac1e2 --initial-angle-deg -20 --output results/ac1e2_20deg_repeat
```

| 工况 | 初始状态 | 观察量 |
| --- | --- | --- |
| 0° | 估计法向竖直 | 运动纠偏使估计角偏离零点 |
| −20° | 估计法向倾斜 | 估计角初始向零更新，随后可能越过零点 |

## 机械臂与接触

FR3 安装半径 20 mm 的刚性球头，球心距法兰 80 mm，工具质量 0.150 kg。球心从 $x=0.450$ m 静止出发，预载为 9.98 N。参考值在 36 s 内沿五次曲线从 0.550 m 移至 0.750 m，$z_d=0.220$ m。接触插件沿基座 $+Z$ 方向对球心施加单侧弹簧阻尼反力。平面高度为 0.200 m，刚度为 $10^6$ N/m，阻尼为 $10^3$ N·s/m。控制器使用外力残差估计的有符号竖直分量，经 5 Hz 低通滤波，滤波器从预载初始化。

## 接口与控制器

同一 `ros2_control` 控制器向各关节写入力矩。笛卡尔运动增益为 $k_p=25$ 和 $k_v=22$，第 1、3、5、6、7 轴的姿态保持增益为 100 和 20。取 $e_p=p_d-p$、$r=\dot e_p+(11-\sqrt{96})e_p$，AC1E2 积分下式。

$$
\dot{\hat\theta}_A=\operatorname{Proj}_{[-20.5^\circ,20.5^\circ]}\!
\left(\hat\theta_A,\;\gamma_A\frac{u_f}{f_d}
[\cos\hat\theta_A,\;\sin\hat\theta_A]r\right),
\qquad u_f=f_d+(f_d-f_m).
$$

估计角确定基座 $X/Z$ 平面内的施力法向。从首个控制周期起，更新律使用 $u_f$。首秒内，执行器从竖直预载混合到按估计法向施力，同时逐渐施加笛卡尔运动指令。CSV 记录角估计、投影后的更新速度、混合系数、$u_f$、执行力指令分量和各轴下发力矩。

## 参数与构建

修改 C++ 后执行 `./scripts/build.sh` 并加载 `scripts/simulation_env.sh`。主运行及复算的物理步长分别为 50 μs 和 25 μs，控制与接触记录周期均为 1 ms。启动入口设置初始角和标定后的自适应增益，共用参数提供参考工况，启动文件生成带载机器人描述。

[启动入口](../../../src/fr3_hmfc/launch/cartesian-ac1e2-sphere.launch.py) · [共用参数](../../../src/fr3_hmfc/config/cartesian-ac1e2-sphere.yaml) · [角度更新律](../../../src/fr3_hmfc/include/fr3_hmfc/ac1e2_estimator.hpp)

使用下列命令对主运行重新生成 LaTeX 标注的 PNG 和矢量 PDF。

```bash
root=results/ac1e2_iac1e2_paired
for angle in 0 20; do
    python3 scripts/fic1_sphere_plot.py --ac1e2 --curves-only \
        --run "$root/ac1e2_${angle}deg/gazebo" --figures "$root/ac1e2_${angle}deg/figures"
done
```

## 验证与结果

四次运行均完成 36 s、各 36,001 个控制样本，通过接触、间隙、关节限制和刚性 MATLAB ODE 对照。0° 工况的最大角漂移为 11.9°，发生于 0.427 s。−20° 工况在 1.06 s 进入并保持在 ±1° 内。冻结的增益为 5.52。

| 工况及步长 | 反力最小值（N） | 反力最大值（N） | 末端切向误差（μm） | 力矩限幅采样 |
| --- | ---: | ---: | ---: | ---: |
| AC1E2 0°, 50 μs | 9.73 | 10.6 | 0.0663 | 0 |
| AC1E2 0°, 25 μs | 9.85 | 10.6 | 0.0658 | 0 |
| AC1E2 −20°, 50 μs | 9.71 | 10.1 | 0.0663 | 0 |
| AC1E2 −20°, 25 μs | 9.71 | 10 | 0.0658 | 0 |

![0° 工况估计角](../../figures/ac1e2_fr3_0deg/ac1e2_adaptation.png)

| 信号 | 0° | −20° |
| --- | ---: | ---: |
| 球心位置 | [PNG](../../figures/ac1e2_fr3_0deg/ac1e2_position.png) · [PDF](../../figures/ac1e2_fr3_0deg/ac1e2_position.pdf) | [PNG](../../figures/ac1e2_fr3_20deg/ac1e2_position.png) · [PDF](../../figures/ac1e2_fr3_20deg/ac1e2_position.pdf) |
| 位置跟踪误差 | [PNG](../../figures/ac1e2_fr3_0deg/ac1e2_position_error.png) · [PDF](../../figures/ac1e2_fr3_0deg/ac1e2_position_error.pdf) | [PNG](../../figures/ac1e2_fr3_20deg/ac1e2_position_error.png) · [PDF](../../figures/ac1e2_fr3_20deg/ac1e2_position_error.pdf) |
| 球心速度 | [PNG](../../figures/ac1e2_fr3_0deg/ac1e2_velocity.png) · [PDF](../../figures/ac1e2_fr3_0deg/ac1e2_velocity.pdf) | [PNG](../../figures/ac1e2_fr3_20deg/ac1e2_velocity.png) · [PDF](../../figures/ac1e2_fr3_20deg/ac1e2_velocity.pdf) |
| 接触力 | [PNG](../../figures/ac1e2_fr3_0deg/ac1e2_contact_force.png) · [PDF](../../figures/ac1e2_fr3_0deg/ac1e2_contact_force.pdf) | [PNG](../../figures/ac1e2_fr3_20deg/ac1e2_contact_force.png) · [PDF](../../figures/ac1e2_fr3_20deg/ac1e2_contact_force.pdf) |
| 控制输入 | [PNG](../../figures/ac1e2_fr3_0deg/ac1e2_control_input.png) · [PDF](../../figures/ac1e2_fr3_0deg/ac1e2_control_input.pdf) | [PNG](../../figures/ac1e2_fr3_20deg/ac1e2_control_input.png) · [PDF](../../figures/ac1e2_fr3_20deg/ac1e2_control_input.pdf) |
| 关节力矩 | [PNG](../../figures/ac1e2_fr3_0deg/ac1e2_joint_torque.png) · [PDF](../../figures/ac1e2_fr3_0deg/ac1e2_joint_torque.pdf) | [PNG](../../figures/ac1e2_fr3_20deg/ac1e2_joint_torque.png) · [PDF](../../figures/ac1e2_fr3_20deg/ac1e2_joint_torque.pdf) |
| 关节速度 | [PNG](../../figures/ac1e2_fr3_0deg/ac1e2_joint_velocity.png) · [PDF](../../figures/ac1e2_fr3_0deg/ac1e2_joint_velocity.pdf) | [PNG](../../figures/ac1e2_fr3_20deg/ac1e2_joint_velocity.png) · [PDF](../../figures/ac1e2_fr3_20deg/ac1e2_joint_velocity.pdf) |
| 关节位置 | [PNG](../../figures/ac1e2_fr3_0deg/ac1e2_joint_position.png) · [PDF](../../figures/ac1e2_fr3_0deg/ac1e2_joint_position.pdf) | [PNG](../../figures/ac1e2_fr3_20deg/ac1e2_joint_position.png) · [PDF](../../figures/ac1e2_fr3_20deg/ac1e2_joint_position.pdf) |
| 估计角 | [PNG](../../figures/ac1e2_fr3_0deg/ac1e2_adaptation.png) · [PDF](../../figures/ac1e2_fr3_0deg/ac1e2_adaptation.pdf) | [PNG](../../figures/ac1e2_fr3_20deg/ac1e2_adaptation.png) · [PDF](../../figures/ac1e2_fr3_20deg/ac1e2_adaptation.pdf) |

- AC1E2 0° · [50 μs 控制](../../../results/ac1e2_iac1e2_paired/ac1e2_0deg/gazebo/ac1e2_controller.csv) · [50 μs 接触](../../../results/ac1e2_iac1e2_paired/ac1e2_0deg/gazebo/ac1e2_contact.csv) · [25 μs 控制](../../../results/ac1e2_iac1e2_paired/ac1e2_0deg/half_step/ac1e2_controller.csv) · [25 μs 接触](../../../results/ac1e2_iac1e2_paired/ac1e2_0deg/half_step/ac1e2_contact.csv) · [MATLAB ODE](../../../results/ac1e2_iac1e2_paired/ac1e2_0deg/ode/ac1e2_ode.csv)
- AC1E2 −20° · [50 μs 控制](../../../results/ac1e2_iac1e2_paired/ac1e2_20deg/gazebo/ac1e2_controller.csv) · [50 μs 接触](../../../results/ac1e2_iac1e2_paired/ac1e2_20deg/gazebo/ac1e2_contact.csv) · [25 μs 控制](../../../results/ac1e2_iac1e2_paired/ac1e2_20deg/half_step/ac1e2_controller.csv) · [25 μs 接触](../../../results/ac1e2_iac1e2_paired/ac1e2_20deg/half_step/ac1e2_contact.csv) · [MATLAB ODE](../../../results/ac1e2_iac1e2_paired/ac1e2_20deg/ode/ac1e2_ode.csv)

[绘图脚本](../../../scripts/fic1_sphere_plot.py) · [验证和数据哈希](../../../results/ac1e2_iac1e2_paired/comparison.json)
