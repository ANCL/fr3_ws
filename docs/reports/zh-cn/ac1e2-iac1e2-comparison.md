# AC1E2 与 IAC1E2 的 FR3 配对仿真

[English](../ac1e2-iac1e2-comparison.md) | [简体中文](ac1e2-iac1e2-comparison.md)

−20° 工况比较两种方法纠正初始法向误差的过程。0° 工况比较两种方法在运动纠偏期间偏离正确估计的程度，并用同样带直接力反馈的 FIC1 作为接触反力基准。[AC1E2 仿真指南](ac1e2-fr3.md) · [IAC1E2 仿真指南](iac1e2-fr3-20deg.md)

## 快速开始

将 `hmfc` 与 `fr3_ws` 放在同一父目录，在已构建的 FR3 工作区内运行下列命令。使用新的输出目录。无界面批处理在记录 36 s 后关闭进程。交互界面命令见各工况指南。

```bash
source scripts/simulation_env.sh
root="$PWD/results/ac1e2_iac1e2_repeat"
for mode in ac1e2 iac1e2; do
    python3 scripts/fic1_run.py "--$mode" --initial-angle-deg -1 --stationary-reference \
        --output "$root/calibration_final/$mode"
done
for step in gazebo half_step; do
    physics_step=0.00005
    if [ "$step" = half_step ]; then physics_step=0.000025; fi
    for mode in ac1e2 iac1e2; do
        for angle in 0 -20; do
            python3 scripts/fic1_run.py "--$mode" --initial-angle-deg "$angle" \
                --physics-step "$physics_step" --output "$root/${mode}_${angle#-}deg/$step"
        done
    done
    python3 scripts/fic1_run.py --fic1-force-feedback --physics-step "$physics_step" \
        --output "$root/fic1_0deg/$step"
done
matlab -batch "addpath('../hmfc/src','scripts'); ac1e2_ode('$root',5.5151569595933072)"
python3 scripts/ac1e2_verify.py --root "$root"
python3 scripts/ac1e2_pair_plot.py --root "$root" --figures "$root/figures"
```

## 共同模型与控制

FR3 使用半径 20 mm 的球头在水平无摩擦台面上跟踪。两种控制器从同一静止构型出发，预载为 9.98 N。初始切向跟踪误差为 100 mm，参考点在 36 s 内继续前进 200 mm。两者共用 $k_p=25$、$k_v=22$、$k_f=1$、首秒启动混合、5 Hz 测力滤波及关节力矩限幅。

两法的初始有效角相等。水平面工况的有符号估计误差为 $z_A=\hat\theta_A$ 和 $z_I=\bar\theta$。FIC1 基准使用真实竖直法向，沿用相同的力反馈和启动混合。

## 增益标定

在初始静止构型，记 $J_{xz}$ 为基座 $X/Z$ 平面的平移雅可比，$S=J_{xz}M^{-1}J_{xz}^{\mathsf T}$。令法向加速度为零，得到约束切向惯量 $m_*=(S_{xx}-S_{xz}^2/S_{zz})^{-1}=1.47$ kg。其余五个姿态坐标由反馈控制。代入 $a=\gamma_I f_d=2$ 和 $\nu=11+\sqrt{96}$，得到匹配增益 $\gamma_A=m_*a(\nu-a)/f_d=5.52$。

标定时将切向参考固定在 0.450 m，于 2 s 注入 −1° 扰动，在 2.5–3.5 s 内对角误差幅值取对数并拟合斜率。正式仿真中，两个 AC1E2 工况使用同一冻结增益，两种控制器均从激活时更新估计。

## 验证方法

Gazebo 的控制与日志周期均为 1 ms，物理步长为 50 μs 或 25 μs。独立的 MATLAB R2026b ODE 通过 Robotics System Toolbox 导入同一带载 URDF，积分关节运动、约束球心法向加速度为零，并联立求解刚性反力和瞬时力反馈。IAC1E2 使用解析有效角动力学，AC1E2 通过事件定位实现区间投影。Gazebo 使用柔顺接触和采样滤波测力。两端沿用相同的增益和启动轨迹。

各工况以控制器激活为时间零点。验证脚本核对接触保持、工具间隙、关节限制、力矩限幅、估计律和力指令分量。半步长比较要求最大球心位置差小于 0.1 mm，有效角差小于 0.1°。ODE 对照要求 8 s 后位置和速度差小于 1 mm 和 5 mm/s，2 s 后反力和有效角差小于 0.5 N 和 1°。反力误差按物理步内反力极值计算。结果同时报告全程最大差异。

[MATLAB ODE](../../../scripts/ac1e2_ode.m) · [验证脚本](../../../scripts/ac1e2_verify.py) · [绘图脚本](../../../scripts/ac1e2_pair_plot.py)

## 配对结果

实测 AC1E2 衰减率为 1.97 s⁻¹，IAC1E2 为 2.00 s⁻¹，相差 1.63%。

### −20° 初始误差

进入并保持时间从该采样起至 36 s 均满足 ±1°。越零量为最大正向角。

| 方法及步长 | 0.25 s（°） | 1 s（°） | 2 s（°） | 进入并保持 ±1°（s） | 越零量（°） |
| --- | ---: | ---: | ---: | ---: | ---: |
| AC1E2, 50 μs | -10.9 | -1.15 | -0.107 | 1.06 | 0.000365 |
| AC1E2, 25 μs | -10.9 | -1.15 | -0.107 | 1.06 | 0.000365 |
| AC1E2, ODE | -10.9 | -1.16 | -0.105 | 1.07 | 2.48e-11 |
| IAC1E2, 50 μs | -12.2 | -2.91 | -0.404 | 1.54 | 7.27e-05 |
| IAC1E2, 25 μs | -12.2 | -2.91 | -0.404 | 1.54 | 7.46e-05 |
| IAC1E2, ODE | -12.3 | -2.92 | -0.405 | 1.55 | 0 |

两档步长下，AC1E2 均提前 0.48 s 进入并保持在 ±1° 内，IAC1E2 的正向越零量均更小。

![有符号角误差](../../figures/ac1e2_iac1e2_paired/negative_initial_angle.png)

### 0° 初始误差

力指标按激活后的仿真时间对齐，取接触插件的实际反力差 $\Delta f=f-f_{\mathrm{FIC1}}$。图中另画滤波反馈 $f_m$。

| 方法及步长 | 最大角漂移（°） | 全程峰值 / RMS（N） | 首秒峰值（N） | 首秒后峰值（N） |
| --- | ---: | ---: | ---: | ---: |
| AC1E2, 50 μs | 11.9 | 0.626 / 0.0754 | 0.626 | 0.331 |
| AC1E2, 25 μs | 11.9 | 0.626 / 0.0754 | 0.626 | 0.331 |
| AC1E2, ODE | 11.9 | 0.613 / 0.075 | 0.613 | 0.343 |
| IAC1E2, 50 μs | 0.000725 | 6.46e-05 / 1.15e-05 | 6.45e-05 | 6.46e-05 |
| IAC1E2, 25 μs | 0.000745 | 6.63e-05 / 1.18e-05 | 6.63e-05 | 6.63e-05 |
| IAC1E2, ODE | 0 | 0 / 0 | 0 | 0 |

步长减半后，三个 0° 工况反力曲线的最大变化均为 0.118 N，出现在首秒。IAC1E2 相对 FIC1 的微小反力差低于步长变化引起的差异，AC1E2 相对 FIC1 的反力差在两档步长下均清晰可辨。

![角漂移、滤波反馈和反力差](../../figures/ac1e2_iac1e2_paired/zero_initial_angle.png)

[−20° 矢量图](../../figures/ac1e2_iac1e2_paired/negative_initial_angle.pdf) · [0° 矢量图](../../figures/ac1e2_iac1e2_paired/zero_initial_angle.pdf)

### 物理步长与 MATLAB 对照

下表为 50 μs 主运行与 ODE 的最大差异，格式为全程 / 验收窗口。

| 工况 | 位置差（mm） | 速度差（mm/s） | 反力差（N） | 角差（°） |
| --- | ---: | ---: | ---: | ---: |
| AC1E2 0° | 0.14 / 0.01 | 0.652 / 6.55e-05 | 0.254 / 0.000801 | 0.0469 / 0.00396 |
| AC1E2 −20° | 0.0227 / 0.01 | 0.165 / 6.55e-05 | 0.254 / 0.00376 | 0.0243 / 0.00198 |
| IAC1E2 0° | 0.0227 / 0.0156 | 0.165 / 0.00115 | 0.254 / 0.00284 | 0.000725 / 0.000382 |
| IAC1E2 −20° | 0.051 / 0.0156 | 0.174 / 0.00115 | 0.254 / 0.00535 | 0.0288 / 0.00117 |
| FIC1 0° | 0.0227 / 0.0152 | 0.165 / 0.00109 | 0.254 / 0.00281 | 0 / 0 |

五个工况的两档结果均保持接触并通过关节、间隙、末态反力和 ODE 检查，力矩限幅计数均为零。减半步长后，最大位置差为 4.25 μm，最大角差为 0.00295°。AC1E2 的 0° 工况反力峰值为 10.6 N，高于早期 FIC1 指南的 10.5 N 上限。

- AC1E2 0° · [50 μs 控制](../../../results/ac1e2_iac1e2_paired/ac1e2_0deg/gazebo/ac1e2_controller.csv) · [50 μs 接触](../../../results/ac1e2_iac1e2_paired/ac1e2_0deg/gazebo/ac1e2_contact.csv) · [25 μs 控制](../../../results/ac1e2_iac1e2_paired/ac1e2_0deg/half_step/ac1e2_controller.csv) · [25 μs 接触](../../../results/ac1e2_iac1e2_paired/ac1e2_0deg/half_step/ac1e2_contact.csv) · [MATLAB ODE](../../../results/ac1e2_iac1e2_paired/ac1e2_0deg/ode/ac1e2_ode.csv)
- AC1E2 −20° · [50 μs 控制](../../../results/ac1e2_iac1e2_paired/ac1e2_20deg/gazebo/ac1e2_controller.csv) · [50 μs 接触](../../../results/ac1e2_iac1e2_paired/ac1e2_20deg/gazebo/ac1e2_contact.csv) · [25 μs 控制](../../../results/ac1e2_iac1e2_paired/ac1e2_20deg/half_step/ac1e2_controller.csv) · [25 μs 接触](../../../results/ac1e2_iac1e2_paired/ac1e2_20deg/half_step/ac1e2_contact.csv) · [MATLAB ODE](../../../results/ac1e2_iac1e2_paired/ac1e2_20deg/ode/ac1e2_ode.csv)
- IAC1E2 0° · [50 μs 控制](../../../results/ac1e2_iac1e2_paired/iac1e2_0deg/gazebo/iac1e2_controller.csv) · [50 μs 接触](../../../results/ac1e2_iac1e2_paired/iac1e2_0deg/gazebo/iac1e2_contact.csv) · [25 μs 控制](../../../results/ac1e2_iac1e2_paired/iac1e2_0deg/half_step/iac1e2_controller.csv) · [25 μs 接触](../../../results/ac1e2_iac1e2_paired/iac1e2_0deg/half_step/iac1e2_contact.csv) · [MATLAB ODE](../../../results/ac1e2_iac1e2_paired/iac1e2_0deg/ode/iac1e2_ode.csv)
- IAC1E2 −20° · [50 μs 控制](../../../results/ac1e2_iac1e2_paired/iac1e2_20deg/gazebo/iac1e2_controller.csv) · [50 μs 接触](../../../results/ac1e2_iac1e2_paired/iac1e2_20deg/gazebo/iac1e2_contact.csv) · [25 μs 控制](../../../results/ac1e2_iac1e2_paired/iac1e2_20deg/half_step/iac1e2_controller.csv) · [25 μs 接触](../../../results/ac1e2_iac1e2_paired/iac1e2_20deg/half_step/iac1e2_contact.csv) · [MATLAB ODE](../../../results/ac1e2_iac1e2_paired/iac1e2_20deg/ode/iac1e2_ode.csv)
- FIC1 0° · [50 μs 控制](../../../results/ac1e2_iac1e2_paired/fic1_0deg/gazebo/fic1_controller.csv) · [50 μs 接触](../../../results/ac1e2_iac1e2_paired/fic1_0deg/gazebo/fic1_contact.csv) · [25 μs 控制](../../../results/ac1e2_iac1e2_paired/fic1_0deg/half_step/fic1_controller.csv) · [25 μs 接触](../../../results/ac1e2_iac1e2_paired/fic1_0deg/half_step/fic1_contact.csv) · [MATLAB ODE](../../../results/ac1e2_iac1e2_paired/fic1_0deg/ode/fic1_ode.csv)

[验证结果、配置和数据哈希](../../../results/ac1e2_iac1e2_paired/comparison.json)
