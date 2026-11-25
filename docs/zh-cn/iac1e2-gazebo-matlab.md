# IAC1E2 FR3 −20° Gazebo 与 MATLAB 对照

[English](../iac1e2-gazebo-matlab.md) | [简体中文](iac1e2-gazebo-matlab.md)

两端使用同一预载球头，初始有效法向误差均为 −20°，力反馈增益取 $k_f=1$。本文比较 Gazebo 七轴柔顺接触与 MATLAB 带载两轴刚性接触 ODE。[Gazebo 指南](iac1e2-fr3-20deg.md) · [MATLAB 指南](../../../hmfc/docs/zh-cn/iac1e2-fr3-20deg.md)

## 快速开始

将 `fr3_ws` 与 `hmfc` 放在同一父目录，并切换到各自的 IAC1E2 分支。可按 [Gazebo 指南](iac1e2-fr3-20deg.md#快速开始) 打开交互界面。以下命令在已构建的 `fr3_ws` 根目录运行。对照需要 MATLAB 与 NumPy，绘图脚本使用 Matplotlib 和 LaTeX。

```bash
source scripts/simulation_env.sh
run="$PWD/results/iac1e2_reproduction"
python3 scripts/fic1_run.py --iac1e2 --output "$run/gazebo"
python3 scripts/fic1_run.py --iac1e2 --physics-step 0.000025 --output "$run/half_step"
matlab -batch "addpath('../hmfc/src'); iac1e2_simulation('$run/reference');"
python3 scripts/iac1e2_verify.py --run "$run/gazebo" --half-step "$run/half_step" --ode "$run/reference/iac1e2_ode.csv"
python3 scripts/fic1_sphere_plot.py --run "$run/gazebo" --iac1e2-ode "$run/reference/iac1e2_ode.csv" --figures "$run/figures"
```

## 模型与接口

| 共同设置 | 值 |
| --- | --- |
| 几何及载荷 | 水平面位于 0.200 m，球半径 20 mm，球心偏置 80 mm，工具质量 0.150 kg |
| 初始状态 | 球心 $x=0.450$ m，零速度，预载 9.98 N，$\bar\theta_0=-20^\circ$ |
| 参考值 | $x_d$ 在 36 s 内从 0.550 m 移至 0.750 m，$z_d=0.220$ m，$f_d=10$ N |
| 控制 | $k_p=25$、$k_v=22$、$k_f=1$、$\gamma=0.2$，首秒五次混合 |

Gazebo 驱动七轴，其中五轴采用关节姿态反馈。球心初始高度比刚性模型低 9.98 μm，以建立弹簧预载。控制器每 1 ms 反馈一次经滤波的外力估计的有符号竖直分量。滤波器从配置的预载初始化，使起始值独立于激活前的滤波预热时长。MATLAB 用固定其余关节的两轴平面模型积分第 2、4 轴的运动，联立求解法向力反馈与刚性反力。ODE 输出网格为 2 ms，自适应积分最大步长为 0.01 s，采用同样的预载到控制指令的启动混合。

## 对照方法与验收

两端以控制器激活为时间零点，直接比较基座坐标系下的球心。脚本核对工具参数、增益、初始角和参考轨迹，并将 ODE 信号插值到 Gazebo 时刻。力差取 Gazebo 接触插件在各个记录区间的物理步反力最小值和最大值。关节曲线按 FR3 实际编号对照第 2、4 轴，力矩均采用含重力项的总力矩。

验收沿用 IAC1 的收敛后对照阈值。8 s 后位置差和速度差须小于 1 mm 和 5 mm/s，2 s 后力差和角差须小于 0.5 N 和 1°。每次运行须保持接触，满足关节、力矩和间隙限制，并于 2 s 内进入 ±1°。激活时的估计力与预载相差须小于 0.25 N。验证脚本用实测力和估计法向核对力指令的两个分量。物理步长减半后，球心位置和有效角的最大变化须小于 0.1 mm 和 0.1°。[验收脚本](../../scripts/iac1e2_verify.py)

## 对照结果

| 对照指标 | 50 μs 与 MATLAB | 25 μs 与 MATLAB |
| --- | ---: | ---: |
| 全程最大位置差（mm） | 11.9 | 11.9 |
| 全程最大速度差（mm/s） | 26.9 | 26.9 |
| 全程最大反力差（N） | 0.766 | 0.766 |
| 全程最大有效角差（°） | 0.317 | 0.318 |
| 8 s 后最大位置差（μm） | 15.6 | 15.7 |
| 8 s 后最大速度差（μm/s） | 9.2 | 9.2 |
| 2 s 后最大反力差（N） | 0.0503 | 0.0503 |
| 2 s 后最大有效角差（°） | 0.0501 | 0.0502 |

两档 Gazebo 均保持 36 s 接触，记录 36,001 个控制采样，无力矩限幅。物理步长减半后，球心位置和有效角的最大变化分别为 3.21 μm 和 0.00257°。50 μs 和 25 μs 运行的激活力估计分别为 10 N 和 9.98 N。

50 μs 仿真的有效角在 1.54 s 后保持在 ±1° 内，刚性 ODE 为 1.48 s。最大的运动差异发生在启动段，此时 Gazebo 的保持关节仍可运动，接触也会产生形变。Gazebo 反力为 9.5–10.1 N，刚性 ODE 为 9.98–10.3 N。主运行在启动混合后由直接力反馈提供的最大修正量为 0.29 N，2 s 后力估计与实际反力最大误差为 0.0111 N。Gazebo 最终切向跟踪误差为 3.12 μm。

![实际反力、估计力及 ODE 反力](../figures/iac1e2_fr3_20deg_comparison/iac1e2_contact_force.png)

[验收脚本](../../scripts/iac1e2_verify.py) · [对照指标与哈希](../../results/iac1e2_fr3_20deg/iac1e2_comparison.json) · [50 μs 控制数据](../../results/iac1e2_fr3_20deg/gazebo/iac1e2_controller.csv) · [50 μs 接触数据](../../results/iac1e2_fr3_20deg/gazebo/iac1e2_contact.csv) · [25 μs 控制数据](../../results/iac1e2_fr3_20deg/half_step/iac1e2_controller.csv) · [25 μs 接触数据](../../results/iac1e2_fr3_20deg/half_step/iac1e2_contact.csv) · [MATLAB ODE 数据](../../../hmfc/results/iac1e2_fr3_20deg/iac1e2_ode.csv)
