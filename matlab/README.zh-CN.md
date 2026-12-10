# U1 平面 FR3 刚性接触仿真

[English](README.md) | [简体中文](README.zh-CN.md)

## 快速开始

从工作空间根目录运行[七组仿真](run_iac2e2.m)。需要 MATLAB、Python 3、NumPy、Matplotlib 和 LaTeX，命令行应能找到相应程序。运行时无需启动 ROS 或 Gazebo。

```bash
cd matlab
matlab -batch "run_iac2e2"
```

每次运行都会覆盖工作空间根目录下 `results/matlab/iac2e2/data/` 中的七份轨迹和 `metrics.csv`。同级目录 `figures/` 中的 `rigid_comparison_u1.pdf` 和 `rigid_parameter_locking_u1.pdf` 展示前 6 s 的响应。

## 模型与控制

[平面 FR3 模型](models/fr3_planar_source.json)初始与倾角为 4° 的平面保持刚性接触，切向初速度为 30 mm/s，目标法向力为 10 N。切向参考位置为 40 mm 或 40 + 12 sin(t) mm，时间以秒计。

IAC 将动量投影到固定的初始切向量上。前四组的初始角度误差为 −8°，分别在恒定和正弦参考下比较力增益 0 和 2。其余三组采用正弦参考，初始角度误差为零，力增益为 2，比较 FIC、IAC 和 AC 的参数锁定表现。

## 配置与验证

[仿真主程序](src/iac2e2_simulation.m)定义工况，调用 ode45 积分 16 s，每 2 ms 输出一次。模型和辅助函数来自 hmfc 提交 `b1e0209`。在本目录的 MATLAB 中执行 `addpath('src'); metrics = iac2e2_simulation();` 可单独运行数值仿真。在终端执行 `python3 scripts/make_figures.py` 可用已有数据重新绘图。

MATLAB R2026b Update 1 下七组仿真全部通过，检查项包括接触力边界、动力学残差和 IAC 参数锁定。八份 CSV 与 U1 存档逐字节一致。正弦参考下，力增益从 0 提高到 2 后，力误差绝对值峰值从 2.34 N 降至 0.743 N。参数锁定试验中，IAC 与 FIC 的响应重合，AC 角度误差峰值为 1.82°。
