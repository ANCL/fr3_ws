# FR3 exp020 零切向位移 IAC1E2 摩擦鲁棒性

[English](../iac1e2-exp020-friction.md) | [简体中文](iac1e2-exp020-friction.md)

以 [exp020 零切向位移力调节](iac1e2-exp020-regulation.md)为基础，在相同的切向扰动下比较三档摩擦。软件 EE 的 X/Y 参考、工具姿态参考、**4 N** 法向目标和 **0°** 初始有效角保持一致。切向扰动使接触产生可测的剪切力，便于评估摩擦对法向力和角度估计的影响。

## 快速开始

在已构建的实验工作树运行。Gazebo 记录 12 s 后继续打开。

```bash
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-iac1e2-exp020-regulation.launch.py gui:=true friction_mu:=0.5 tangent_disturbance:=1.5 output_dir:="$PWD/results/iac1_tracking_exp020/friction_gui_$(date +%Y%m%d_%H%M%S)"
```

## 无界面运行与绘图

三档主物理步长为 50 μs，复核步长为 25 μs。控制与记录周期均为 1 ms。扰动单位是 N。

```bash
root="$PWD/results/iac1_tracking_exp020/friction_repeat_$(date +%Y%m%d_%H%M%S)"
python3 scripts/fic1_run.py --iac1e2-exp020-regulation --friction-mu 0   --tangent-disturbance 1.5 --output "$root/mu00"
python3 scripts/fic1_run.py --iac1e2-exp020-regulation --friction-mu 0.2 --tangent-disturbance 1.5 --output "$root/mu02"
python3 scripts/fic1_run.py --iac1e2-exp020-regulation --friction-mu 0.5 --tangent-disturbance 1.5 --output "$root/mu05"
python3 scripts/fic1_run.py --iac1e2-exp020-regulation --friction-mu 0.5 --tangent-disturbance 1.5 --physics-step 0.000025 --output "$root/mu05_half"
python3 scripts/iac1e2_exp020_friction_report.py "$root"
```

## 接触与控制

- 球面直径 15 mm，台面高 165 mm。法兰到球心 235.5 mm，到软件 EE 103.4 mm。使用同一工具模型、垂直初态、1 N 预载与 0.5 s 法向力上升参考。
- 球面接触插件沿用原法向弹簧阻尼模型。接触期间，在球面最低点用接触点的切向速度积分弹性剪切位移，切向刚度取 $2.00\times10^3$ N/m；当试算摩擦超过 $\mu f_n$ 时，将切向力投影回库仑圆盘并更新弹性位移。失接触时清除剪切状态。速度包含球体转动的贡献，摩擦力矩按球面作用点换算。
- 在 Gazebo 仿真时间 **3–5 s** 和 **7–9 s**，分别在球心沿基坐标 (+X) 和 (-X) 注入峰值 **1.5 N** 的切向扰动。每次加载和卸载各用 0.25 s 平滑过渡。三档使用同一扰动曲线。
- 控制器及增益沿用零位移工况。力反馈取估计外力的有符号 Z 分量，接触插件另记录法向反力、二维摩擦力、扰动、步内摩擦上限利用率及滑移时间。摩擦系数 **0、0.2、0.5** 和切向刚度均为仿真设定，实机摩擦与载荷仍需标定。

[接触模型](../../../src/fr3_hmfc/src/cartesian-fic1-sphere-contact.cpp) · [启动入口](../../../src/fr3_hmfc/launch/cartesian-iac1e2-exp020-regulation.launch.py) · [分析与绘图](../../../scripts/iac1e2_exp020_friction_report.py)

## 验证与结果

脚本核查扰动时程一致、接触保持、切向参考恒定及摩擦上限。评估指标包含扰动窗口内的法向力误差、恢复阶段的力误差、切向漂移、工具倾角、有效角和力矩限幅。按仿真时间对齐主运行和半步长复核。

扰动窗口内的验收门限为法向力误差不超过 0.4 N，卸载后从 11 s 起不超过 0.1 N。另检查连续接触、全程切向漂移不超过 5 mm、工具倾角不超过 0.25°、有效角不越过 exp020 的 25° 限值，以及未触发力矩限幅。

### 1.5 N 扰动

| 摩擦系数 | 摩擦力峰值（N） | 扰动期间最大力误差（N） | 最大切向漂移（mm） | 最大有效角绝对值（°） | 结果 |
| --- | ---: | ---: | ---: | ---: | --- |
| 0 | 0 | 1.94 | 13.2 | 6.98 | 约 3.35 s 触发力、姿态或状态联合保护，末帧倾角 2.86° |
| 0.2 | 0.784 | 1.42 | 9.54 | 25.0 | 发生 0.358 s 滑移，约 4.68 s 触发有效角保护 |
| 0.5 | 1.46 | 0.0983 | 0.495 | 1.54 | 完成 12 s，未发生滑移，满足验收条件 |

两档步长的 μ = 0.5 工况均通过，25 μs 与 50 μs 的法向力最大差约为 (1.14\times10^{-5}) N。该工况的最高工具倾角为 0.122°，卸载后力误差峰值为 0.00143 N。较高摩擦组的接触剪切力抵消了大部分外加切向载荷。结果适用于本试验的静止调节、给定扰动与接触参数。

触发保护的两组会以运行错误退出，脚本保留其停止前数据和控制器日志，供对照报告读取。 [1.5 N 数据与对照](../../../results/iac1_tracking_020/friction/friction_comparison.json) · [对照曲线](../../../results/iac1_tracking_020/friction/friction_comparison.pdf)

### 0.2 N 扰动

用相同命令将扰动改为 `0.2`，为三档创建单独的输出目录。此组省略半步长运行，比较脚本会读取三个主运行。

| 摩擦系数 | 摩擦力峰值（N） | 扰动期间最大力误差（N） | 最大切向漂移（mm） | 最大工具倾角（°） | 结果 |
| --- | ---: | ---: | ---: | ---: | --- |
| 0 | 0 | 0.248 | 2.37 | 0.581 | 完成 12 s，超过 0.25° 姿态门限 |
| 0.2 | 0.195 | 0.0131 | 0.0659 | 0.0162 | 完成 12 s，满足验收条件 |
| 0.5 | 0.195 | 0.0131 | 0.0659 | 0.0162 | 完成 12 s，满足验收条件 |

两档非零摩擦均处于黏着区，切向弹性响应近似相同。两档与无摩擦组的差异主要体现在扰动期间的姿态和法向力误差。 [0.2 N 数据与对照](../../../results/iac1_tracking_020/friction/lower/friction_comparison.json) · [对照曲线](../../../results/iac1_tracking_020/friction/lower/friction_comparison.pdf)

结果目录中的 `regulation.csv` 记录控制器数据，`contact.csv` 记录物理接触数据。每个工况的 PDF 包含力与自适应、位置与速度及关节响应。
