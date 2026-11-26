# FR3 exp020 零切向位移 IAC1E2 力调节

[English](../iac1e2-exp020-regulation.md) | [简体中文](iac1e2-exp020-regulation.md)

在 [exp020 Gazebo 模型](iac1-tracking-exp020-model.md)上，以垂直于台面的工具轴和零切向位移参考检验 **4 N** 力调节。水平面的真实倾角和初始有效估计角均为 **0°**，适应律全程开启。切向位置与姿态恒定，法向位移由接触柔顺性和力控制决定。

## 快速开始

从已构建的实验工作树启动。记录 12 s 后窗口继续打开，机械臂继续调节到目标力。

```bash
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-iac1e2-exp020-regulation.launch.py gui:=true output_dir:="$PWD/results/iac1_tracking_exp020/gui_$(date +%Y%m%d_%H%M%S)"
```

## 无界面运行

主物理步长为 50 μs，复核步长为 25 μs。两个工况的控制和记录周期均为 1 ms。各次运行使用新的输出目录。

```bash
run_root="$PWD/results/iac1_tracking_exp020/repeat_$(date +%Y%m%d_%H%M%S)"
python3 scripts/fic1_run.py --iac1e2-exp020-regulation --output "$run_root/50us"
python3 scripts/fic1_run.py --iac1e2-exp020-regulation --physics-step 0.000025 --output "$run_root/25us"
python3 scripts/iac1e2_exp020_regulation_report.py "$run_root/50us" --half "$run_root/25us"
```

## 实验对象及参数

| 项目 | 设置 |
| --- | --- |
| 实机几何 | 台面高 165 mm，球头直径 15 mm，法兰到球心 235.5 mm，法兰到软件 EE 103.4 mm。沿用 exp020 的装夹模型，组合载荷暂取模型算得的 0.806 kg，外形与惯量为近似。 |
| 垂直初态 | 软件 EE 的初始 X/Y 取自 exp020 首帧的运动学位置。固定关节 1，求解垂直接触姿态，工具轴向下对准台面法向，保留原姿态附近的绕轴取向。球心初始高度为台面高度加半径减 1 μm。 |
| 接触 | 无摩擦单侧弹簧阻尼接触，法向刚度 $10^6$ N/m、阻尼 $10^3$ N·s/m 为仿真暂定值。初始预载 1 N，力参考在 0.5 s 内按五次曲线升至 4 N。 |
| 控制目标 | 固定 EE X/Y 和全姿态，同时固定一个冗余关节坐标。X/Y 使用位置、速度增益 100、10，姿态与冗余关节使用 100、20。力比例增益 0.2、自适应增益 0.4，取自随附 exp020 配置。 |

[几何和原始模型](iac1-tracking-exp020-model.md) · [实验参数与初始角](../../../src/fr3_hmfc/config/cartesian-iac1e2-exp020-regulation.yaml)

## 控制和信号

控制器在软件 EE 计算几何雅可比，施力点为球心。用包含七个独立运动坐标的逆动力学保持切向和姿态，法向运动加速度参考取零。力指令为 $u_f=\operatorname{clip}(f_d+0.2(f_d-f_m),0,10)$，沿估计法向施加压力。$f_m$ 为后端 5 Hz 滤波后的有符号竖直外力估计，试验另记录球面接触力真值 $f$。控制器同时记录有效角 $\bar\theta$、内部角 $\hat\theta$ 和动量修正 $\beta$。估计器用真实下发的关节力矩更新动量漂移项。

这是 exp020 实机几何下的静止调节工况。独立的姿态与横向控制用于保持工具垂直，试验从预载接触开始，力反馈读数使用竖直分量。接触建立、力跟踪与角度轨迹的对照依据本工况的记录。

`held_joint` 使用 1–7 的关节编号。控制器先按 ROS 整数类型校验编号，再转换为内部下标。默认工况保持关节 1。

[控制器](../../../src/fr3_hmfc/src/cartesian-iac1e2-exp020-regulation-controller.cpp) · [启动与载荷计算](../../../src/fr3_hmfc/launch/cartesian-iac1e2-exp020-regulation.launch.py) · [核查和绘图脚本](../../../scripts/iac1e2_exp020_regulation_report.py)

## 验证结果

报告检查持续接触、末 2 s 力误差、切向漂移、工具垂直度、有效角、杆部间隙、力矩与变化率。力误差进入 ±0.1 N 后持续满足该界用来定义稳定时间。

两档均通过 12 s 验收。力参考在 0.5 s 到达 4 N，此时起估计力和球面反力持续在 4 N ± 0.1 N 内。主运行全程接触力为 **0.625–4.01 N**，法向位移范围 **3.33 μm**。两档的力矩限幅次数均为零。

| 指标 | 50 μs | 25 μs |
| --- | ---: | ---: |
| 控制记录数 | 12,000 | 12,000 |
| 末 2 s 球面力最大绝对误差（N） | $4.17\times10^{-8}$ | $1.09\times10^{-8}$ |
| 末 2 s 估计力最大绝对误差（N） | $4.11\times10^{-8}$ | $1.07\times10^{-8}$ |
| 最大切向漂移（μm） | 0.571 | 0.570 |
| 最大工具倾角（°） | $1.00\times10^{-4}$ | $1.00\times10^{-4}$ |
| 最大有效角偏离（°） | $1.19\times10^{-7}$ | $1.22\times10^{-7}$ |
| 杆部最小间隙（mm） | 7.50 | 7.50 |

两档在 2 s 之后的球面反力最大差为 $4.23\times10^{-8}$ N。这些误差反映采用同一标称接触与动力学参数的仿真。实机力精度取决于载荷、端头柔顺性、外力估计和台面法向的标定。

修正关节编号校验后，默认 50 µs 步长回归通过。静止调节完成 12 s，末 2 s 球面反力最大误差为 $4.15\times10^{-8}$ N。摩擦系数 0.5、扰动幅值 1.5 N 的工况也通过验收，扰动窗口内最大力误差为 0.0983 N。[静止调节验收](../../../results/controller_compliance_50us/regulation_nominal/regulation_validation.json) · [摩擦扰动验收](../../../results/controller_compliance_50us/regulation_friction/friction_validation.json)

| 文件 | 记录 |
| --- | --- |
| 50 μs | [控制 CSV](../../../results/iac1_tracking_020/regulation_50us/regulation.csv) · [接触 CSV](../../../results/iac1_tracking_020/regulation_50us/contact.csv) · [验收报告](../../../results/iac1_tracking_020/regulation_50us/regulation_validation.json) |
| 25 μs | [控制 CSV](../../../results/iac1_tracking_020/regulation_25us/regulation.csv) · [接触 CSV](../../../results/iac1_tracking_020/regulation_25us/contact.csv) · [验收报告](../../../results/iac1_tracking_020/regulation_25us/regulation_validation.json) |
| 对照与图表 | [步长对照](../../../results/iac1_tracking_020/regulation_50us/regulation_step_comparison.json) · [力与自适应](../../../results/iac1_tracking_020/regulation_50us/force_and_adaptation.pdf) · [位置、速度与姿态](../../../results/iac1_tracking_020/regulation_50us/position_velocity_attitude.pdf) · [关节位置、速度与力矩](../../../results/iac1_tracking_020/regulation_50us/joint_responses.pdf) |

GUI 复核确认记录完成后窗口保持打开，物理仿真继续运行。 [GUI 记录](../../../results/iac1_tracking_020/regulation_gui/gui_validation.json) · [Gazebo 截图](../../../results/iac1_tracking_020/regulation_gui/gazebo.png)
