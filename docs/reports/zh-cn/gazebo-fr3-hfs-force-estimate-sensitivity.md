# FR3 HFS 力估计误差敏感性

[English](../gazebo-fr3-hfs-force-estimate-sensitivity.md)

本试验用 FR3 Run 04 遥测确定误差幅值，以 HFS 带载力估计为基线，评估现有 2 N 笛卡尔纯力控和 3 N IAC1E2 对竖直力反馈误差的响应。

## 快速开始

从工作区根目录启动带界面的 IAC1 波动工况。记录结束后 Gazebo 保持打开，按 Ctrl+C 退出。为每次运行使用新的输出目录。生成误差曲线需要已有的 Run 04 HFS 对照录包。

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
study="$PWD/results/hfs-force-estimate-sensitivity"
python3 scripts/gazebo_fr3_hfs_force_error_profiles.py "$study/profiles"
python3 scripts/gazebo_fr3_hfs_force_error_run.py iac1 "$study/gui-example" \
  --profile "$study/profiles/fluctuation.txt" --gui
```

改用 `force` 运行纯力控，省略 `--profile` 运行基线，省略 `--gui` 在控制器结束且力矩指令归零后自动退出。同一主机并行运行时为每条命令指定不同的 `--domain`。分析脚本读取 `force`、`iac1` 下以 `baseline`、`tare_bias`、`bias`、`drift`、`fluctuation` 命名的运行目录。

```bash
python3 scripts/gazebo_fr3_hfs_force_error_report.py "$study"
```

## 场景与误差模型

沿用 ROS 2 Jazzy、Gazebo Harmonic、带固定夹爪和球头的 HFS 模型及各控制器默认初态。配对试验采用 0.200 ms 物理步长和 5 kHz 控制器管理器配置。现有 ros2 launch 入口的默认步长是 50 µs。解析接触沿用默认零摩擦，控制器参数沿用各自的入口配置。每组内部的五次运行共享相同的机器人、世界和控制 YAML。两种控制器的目标和时程不同，指标分别与各自基线比较。 [HFS 场景](../../models/zh-cn/gazebo-fr3-hfs.md) · [纯力控](gazebo-fr3-hfs-cartesian-force.md) · [IAC1E2](gazebo-fr3-hfs-iac1e2.md)

取 Run 04 力斜坡开始后 5–35 s 的实机 Z 向力估计，减去相同采样时刻的 HFS 对照估计。用最小二乘将差值拟合为常值和线性趋势。对余项作线性插值，以约 50 Hz 重放，达到实测窗口终点时反向播放以连续衔接。去皮偏置用力斜坡开始前至少 20 ms 的去皮样本中位数。Run 12 的去皮阶段也记录到负偏置，中位数和波形拟合采用 Run 04。录包差值同时含真实接触差异和估计误差，用于量级标定与敏感性试验。 [Run 04 实机录包](../../../data/hybrid_run_04_0/metadata.yaml) · [同工况 HFS 对照](gazebo-fr3-hfs-hybrid-run04-friction.md) · [配置生成脚本](../../../scripts/gazebo_fr3_hfs_force_error_profiles.py)

| 工况 | 基座 Z 向的等效反馈误差 |
| --- | --- |
| `baseline` | 零 |
| `tare_bias` | 全程 −2.53 N |
| `bias` | 激活后 1.50 s 开始，在 0.100 s 内过渡至 −0.527 N |
| `drift` | 激活后 1.50 s 开始，以 +0.00726 N/s 线性增长 |
| `fluctuation` | 激活后 1.50 s 开始，在 0.100 s 内渐入去趋势残差，原样本标准差 0.371 N |

## 接口与配置

`HfsHardware` 在现有带载估计和滤波后将基座 Z 向误差变换到刚度坐标系，按机器人对环境的力符号写入 `fr3_tcp/force.*`。控制器按原方式转回基座坐标系并执行去皮。纯力控使用去皮后的 Z 分量，IAC1 使用平面力的模，并在自适应律中使用力反馈。Gazebo 解析接触日志提供独立的仿真法向反力。 [HFS 硬件接口](../../../src/fr3_hmfc/src/gazebo-fr3-hfs-hardware.cpp) · [控制器](../../../src/fr3_joint_controller/src/cartesian_force_controller.cpp)

两个控制器启动入口均接受 `force_error_profile`，文件每行包含以秒为单位的时间和以牛顿为单位的附加误差，中间用空白分隔。第一行时间为零，后续严格递增。相邻点线性插值，末点保持。时间以力矩接口认领为起点，认领前使用首点。省略参数时沿用原有带载估计。运行脚本等待七轴关节速度连续 0.500 s 低于 0.005 rad/s 后激活控制器，并保存 `tracking.csv`、`joint_states.csv`、`contact.csv`、URDF、控制器 YAML 和启动日志。 [运行脚本](../../../scripts/gazebo_fr3_hfs_force_error_run.py)

## 验证与结果

用解析接触日志的法向反力评价压紧力。纯力控比较激活后 2.75–4.00 s，IAC1 比较 5.00–35.0 s。分析脚本核对每组的生成模型、控制器 YAML 和世界文件，检查终止阶段及七轴指令归零。控制器时间与接触日志按 ROS 仿真时间对齐。遥测时钟样本不足时，使用首次接触期间的工具竖直位置对齐。 [结果目录](../../../results/hfs-force-estimate-sensitivity/) · [分析脚本](../../../scripts/gazebo_fr3_hfs_force_error_report.py)

### 纯力控

| 工况 | 解析法向力均值 (N) | 相对 2 N 的 RMSE (N) | 控制器力反馈均值 (N) |
| --- | ---: | ---: | ---: |
| 基线 | 2.00 | 0.00295 | 2.00 |
| 去皮前偏置 | 2.00 | 0.00450 | 2.00 |
| 去皮后偏置 | 2.32 | 0.325 | 1.79 |
| 漂移 | 2.00 | 0.00446 | 2.01 |
| 波动 | 2.12 | 0.124 | 1.88 |

五组均完成并归零。持续的去皮前偏置被零点平均消除。去皮后负偏置使 PI 增加压紧，保持段实际法向力较基线增加 0.321 N。短保持窗口内回放片段的输入均值为 −0.232 N，因此该组 RMSE 包含力均值偏移。实际法向力标准差由 0.00121 N 增至 0.0317 N。 [力与控制输入](../../../results/hfs-force-estimate-sensitivity/force/figures/force.pdf) · [末端运动](../../../results/hfs-force-estimate-sensitivity/force/figures/motion.pdf) · [关节角](../../../results/hfs-force-estimate-sensitivity/force/figures/joint-q.pdf) · [关节速度](../../../results/hfs-force-estimate-sensitivity/force/figures/joint-dq.pdf) · [关节力矩](../../../results/hfs-force-estimate-sensitivity/force/figures/joint-effort.pdf)

### IAC1E2

| 工况 | 解析法向力均值 (N) | 相对 3 N 的 RMSE (N) | X 向位置 RMSE (mm) | 自适应估计末值 (°) |
| --- | ---: | ---: | ---: | ---: |
| 基线 | 2.91 | 0.0957 | 1.39 | 4.45 |
| 去皮前偏置 | 2.91 | 0.0954 | 1.39 | 4.45 |
| 去皮后偏置 | 3.16 | 0.160 | 1.52 | 4.50 |
| 漂移 | 2.84 | 0.162 | 1.36 | 4.44 |
| 波动 | 2.91 | 0.204 | 1.39 | 4.45 |

五组均完成约 80 mm 的参考轨迹并归零。去皮后负偏置使法向力均值升高 0.255 N，控制器反馈均值仍只有 2.63 N。正漂移使法向力均值降低 0.0650 N。波动组的法向力标准差从 0.0133 增至 0.180 N，比较窗口内的最低法向力为 2.45 N。该幅值下波动的主要可见影响是法向力起伏，X 向位置误差和自适应估计末值接近基线。结果采用默认自适应增益 0.001，扰动仅沿基座 Z 轴。 [力与控制输入](../../../results/hfs-force-estimate-sensitivity/iac1/figures/force.pdf) · [末端运动和自适应估计](../../../results/hfs-force-estimate-sensitivity/iac1/figures/motion.pdf) · [关节角](../../../results/hfs-force-estimate-sensitivity/iac1/figures/joint-q.pdf) · [关节速度](../../../results/hfs-force-estimate-sensitivity/iac1/figures/joint-dq.pdf) · [关节力矩](../../../results/hfs-force-estimate-sensitivity/iac1/figures/joint-effort.pdf)

既有 50 µs IAC1 基线在同一窗口的法向力均值为 2.91 N，RMSE 为 0.0948 N。0.200 ms 的零注入复测得到 2.91 N 和 0.0957 N。个别试跑出现激活瞬态或录制缺失，已归档并复跑。最终十组的去皮反馈均值与各自预期值相差小于 0.0100 N。 [统计汇总](../../../results/hfs-force-estimate-sensitivity/summary.json) · [误差配置](../../../results/hfs-force-estimate-sensitivity/profiles/calibration.json) · [试跑归档](../../../results/hfs-force-estimate-sensitivity/attempts/)
