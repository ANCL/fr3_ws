# IAC1E2 FR3 球头接触仿真，初始估计 0°

[English](../iac1e2-fr3-0deg.md) | [简体中文](iac1e2-fr3-0deg.md)

本工况从正确法向和 100 mm 切向跟踪误差出发，观察运动纠偏期间的法向估计。[配对比较报告](ac1e2-iac1e2-comparison.md)

## 快速开始

在已构建的工作区中执行下列命令。完成 36 s 记录后 Gazebo 窗口保持打开，按 Ctrl+C 停止。

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
ros2 launch fr3_hmfc iac1e2_sphere.launch.py gui:=true initial_angle_deg:=0 output_dir:="$PWD/results/iac1e2_0deg_gui"
```

## 运行方式

在 ROS 2 Jazzy 和 Gazebo Harmonic 下可用下列命令批量运行。两档物理步长均使用 1 ms 控制与日志周期。

```bash
python3 scripts/fic1_run.py --iac1e2 --initial-angle-deg 0 --output results/iac1e2_0deg_repeat
python3 scripts/fic1_run.py --iac1e2 --initial-angle-deg 0 --physics-step 0.000025 --output results/iac1e2_0deg_half_repeat
```

## 机械臂与接触

七轴机器人、半径 20 mm 的球头、9.98 N 预载、单侧弹簧阻尼接触和参考轨迹均与 [IAC1E2 −20° 工况](iac1e2-fr3-20deg.md) 相同。球心从 $x=0.450$ m 出发，参考沿定高 $z_d=0.220$ m 的路径从 0.550 m 移至 0.750 m，期望力为 10 N。

## 接口与控制器

`ros2_control` 控制器使用经 5 Hz 滤波的外力估计有符号竖直分量，通过 $u_f=f_d+k_f(f_d-f_m)$ 按估计法向施力。施力与笛卡尔运动指令沿用首秒混合，估计器从首个采样起运行。记录的有效角 $\bar\theta=\hat\theta+\beta$ 含动量修正 $\beta$。激活时取 $\hat\theta(0)=-\beta(0)$，使 $\bar\theta(0)=0$。

## 参数与构建

启动入口以 `initial_angle_deg:=0` 选择本工况。其余增益为 $k_p=25$、$k_v=22$、$k_f=1$ 和 $\gamma_I=0.2$。修改 C++ 后执行 `./scripts/build.sh` 并加载 `scripts/simulation_env.sh`。[启动入口](../../src/fr3_hmfc/launch/iac1e2_sphere.launch.py) · [估计器](../../src/fr3_hmfc/include/fr3_hmfc/iac1_estimator.hpp)

使用下列命令重新生成主运行曲线。

```bash
root=results/ac1e2_iac1e2_paired
python3 scripts/fic1_sphere_plot.py --iac1e2 --curves-only \
    --run "$root/iac1e2_0deg/gazebo" --figures "$root/iac1e2_0deg/figures"
```

## 验证与结果

两次运行均保持 36 s 接触，且各记录 36,001 个控制样本。50 μs 和 25 μs 运行的最大有效角漂移分别为 0.000725° 和 0.000745°。刚性 MATLAB ODE 的有效角保持在零点。

| 工况及步长 | 反力最小值（N） | 反力最大值（N） | 末端切向误差（μm） | 力矩限幅采样 |
| --- | ---: | ---: | ---: | ---: |
| 50 μs | 9.73 | 10.1 | 3.12 | 0 |
| 25 μs | 9.85 | 10 | 3.11 | 0 |

![有效角、内部角和动量修正](../figures/iac1e2_fr3_0deg/iac1e2_adaptation.png)

| 信号 | 0° |
| --- | ---: |
| 球心位置 | [PNG](../figures/iac1e2_fr3_0deg/iac1e2_position.png) · [PDF](../figures/iac1e2_fr3_0deg/iac1e2_position.pdf) |
| 位置跟踪误差 | [PNG](../figures/iac1e2_fr3_0deg/iac1e2_position_error.png) · [PDF](../figures/iac1e2_fr3_0deg/iac1e2_position_error.pdf) |
| 球心速度 | [PNG](../figures/iac1e2_fr3_0deg/iac1e2_velocity.png) · [PDF](../figures/iac1e2_fr3_0deg/iac1e2_velocity.pdf) |
| 接触力 | [PNG](../figures/iac1e2_fr3_0deg/iac1e2_contact_force.png) · [PDF](../figures/iac1e2_fr3_0deg/iac1e2_contact_force.pdf) |
| 控制输入 | [PNG](../figures/iac1e2_fr3_0deg/iac1e2_control_input.png) · [PDF](../figures/iac1e2_fr3_0deg/iac1e2_control_input.pdf) |
| 关节力矩 | [PNG](../figures/iac1e2_fr3_0deg/iac1e2_joint_torque.png) · [PDF](../figures/iac1e2_fr3_0deg/iac1e2_joint_torque.pdf) |
| 关节速度 | [PNG](../figures/iac1e2_fr3_0deg/iac1e2_joint_velocity.png) · [PDF](../figures/iac1e2_fr3_0deg/iac1e2_joint_velocity.pdf) |
| 关节位置 | [PNG](../figures/iac1e2_fr3_0deg/iac1e2_joint_position.png) · [PDF](../figures/iac1e2_fr3_0deg/iac1e2_joint_position.pdf) |
| 估计角 | [PNG](../figures/iac1e2_fr3_0deg/iac1e2_adaptation.png) · [PDF](../figures/iac1e2_fr3_0deg/iac1e2_adaptation.pdf) |

- IAC1E2 0° · [50 μs 控制](../../results/ac1e2_iac1e2_paired/iac1e2_0deg/gazebo/iac1e2_controller.csv) · [50 μs 接触](../../results/ac1e2_iac1e2_paired/iac1e2_0deg/gazebo/iac1e2_contact.csv) · [25 μs 控制](../../results/ac1e2_iac1e2_paired/iac1e2_0deg/half_step/iac1e2_controller.csv) · [25 μs 接触](../../results/ac1e2_iac1e2_paired/iac1e2_0deg/half_step/iac1e2_contact.csv) · [MATLAB ODE](../../results/ac1e2_iac1e2_paired/iac1e2_0deg/ode/iac1e2_ode.csv)

[绘图脚本](../../scripts/fic1_sphere_plot.py) · [验证和数据哈希](../../results/ac1e2_iac1e2_paired/comparison.json)
