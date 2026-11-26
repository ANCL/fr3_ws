# exp020 共享 IAC1E2 跟踪仿真

[English](../iac1e2-exp020-tracking.md) | [简体中文](iac1e2-exp020-tracking.md)

Gazebo 在 exp020 FR3 场景运行 `contact-control-franka` 的 IAC1E2 跟踪代码。场景从实机记录的接近姿态和台面间隙开始。默认工况先寻面和确认接触，之后跟踪静止参考 12 s。短程工况使用正 X 向 10 mm 参考位移。 [exp020 场景](iac1-tracking-exp020-model.md)

## 快速开始

```bash
cd /home/zichen24/Workspace/fr3_ws
./scripts/build.sh
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-iac1e2-exp020-tracking.launch.py gui:=true \
  output_dir:="$PWD/results/exp020_tracking_gui_$(date +%Y%m%d_%H%M%S)"
```

记录最后一个样本后，控制器释放 effort 接口，Gazebo 窗口保持打开。无界面运行器收到完成标记后关闭 Gazebo。

```bash
run_root="$PWD/results/exp020_tracking_$(date +%Y%m%d_%H%M%S)"
python3 scripts/fic1_run.py --iac1e2-exp020-tracking --tracking-dx 0.01 --output "$run_root/50us"
python3 scripts/fic1_run.py --iac1e2-exp020-tracking --tracking-dx 0.01 --physics-step 0.000025 --output "$run_root/25us"
python3 scripts/iac1e2_exp020_tracking_report.py "$run_root/50us" --half "$run_root/25us"
```

## 模型、控制与配置

| 项目 | 设置 |
| --- | --- |
| 几何 | exp020 FR3 使用实机记录的接近姿态、直径 15 mm 的球头和基座系 Z = 165 mm 的台面。软件 EE 和球心分别定义偏移。 |
| 接触 | 跟踪场景从接触建立起使用单侧弹簧阻尼模型，暂定刚度 30 kN/m、阻尼 800 N·s/m。控制器使用 Gazebo 硬件适配器提供的力估计，接触插件另外记录仿真反力。 |
| 共用控制 | IAC1E2 使用 X–Z 平面动力学驱动关节 2、4，其余五轴使用关节 PD。控制器接收基座系反力估计和含工具载荷的模型，输出七轴力矩，重力补偿由后端提供。 |
| 工况配置 | 默认目标 4 N、零位移、10 s 运动参考、接触确认后运行 12 s，寻面力爬升 12 s，接触确认窗口 50 ms。关节 1、3、7 的保持微分增益为 20、20、0.6。随附配置的主机字段使用本机回环地址。 |
| 时钟和限值 | 控制器以仿真机器人时钟为准，目标控制周期 1 ms，默认物理步长 50 µs。核心检查接触、关节偏移、力矩、变化率及模型条件。 |

实机命令行程序和 Gazebo 插件链接同一个 C++ 目标。激活时，Gazebo 适配器用同一份实测状态初始化寻面参考和测力基线。确认接触后，控制库建立跟踪参考。

工况 YAML 提供初始姿态、物理和接触设置、ROS 试验参数、启动默认值及共用 `.conf` 文件名。启动时保存所选 `.conf` 的副本与 SHA-256，同时记录实际初态和物理参数。YAML 使用实机记录的接近姿态时，初态元数据包含实机日志哈希。可通过 `tracking_config`、`dx_m` 和 `dz_m` 覆盖共用配置与 X/Z 参考位移。[共享控制库](../../../src/contact-control-franka/control/force_control.cpp) · [Gazebo 适配器](../../../src/contact-control-franka/adapters/ros2_control/iac1e2_tracking_controller.cpp) · [共用配置](../../../src/contact-control-franka/config/cartesian_iac1e2_exp020_tracking.conf) · [工况 YAML](../../../src/fr3_hmfc/config/cartesian-iac1e2-exp020-tracking.yaml)

## 验证

离线回放将提取后的控制步与原 IAC1E2 回调在同一组状态输入上逐周期比较。495 个周期样本和 5 条退出记录对应一致，力矩、接触标志、活动轴限幅、参考和估计器状态的导出值完全一致。回放程序另检查了重复周期输入。 [回放源码](../../../src/contact-control-franka/tests/iac1e2_replay.cpp)

Gazebo 验收检查初始间隙、持续接触、力和 X–Z 跟踪、关节范围与速度、力矩和变化率、有效角，以及两档物理步长的一致性。脚本输出 `tracking_validation.json` 和位置速度、力与自适应、关节位置速度力矩曲线。图中的笛卡尔速度由记录的位置信号差分获得。运行目录也保留 `tracking.csv`、`contact.csv` 和控制器退出标记。 [验收与绘图脚本](../../../scripts/iac1e2_exp020_tracking_report.py)

两个参考在两档步长下均通过。初始球面间隙为 2.14 mm，约 2.75 s 时确认接触，随后持续接触至少 12 s。四次仿真的接触反力峰值为 6.10 N。从确认接触后 2 s 起比较两档步长，两个工况的最大位置差为 0.174 µm。寻面超时用例按预期退出，原七轴静止调节工况也通过了回归。

| 参考 | X–Z 最大跟踪误差（mm） | 末 2 s 最大力误差（N） |
| --- | --- | --- |
| 零位移 | 0.140 | 0.0844 |
| 正 X 向 10 mm | 0.174 | 0.0989 |

寻面参考移至激活阶段后，两个参考均通过默认 50 µs 步长的回归验收。两组均在 2.75 s 确认接触，随后保持接触 12 s。[零位移验收](../../../results/controller_compliance_50us/tracking/tracking_validation.json) · [10 mm 验收](../../../results/controller_compliance_50us/tracking_10mm/tracking_validation.json)

原 exp020 附件配置在仿真中触发了关节 7 行程保护。本次使用独立的跟踪配置，降低关节 1、3、7 的保持微分增益，并延长寻面爬升和接触确认。新的接触系数用于本次虚拟表面。台架验证时需根据实测工具、接触特性和力估计结果复核。

[汇总结果](../../../results/contact_controller_sim_real/summary.json) · [10 mm 跟踪 CSV](../../../results/contact_controller_sim_real/final_short50/tracking.csv) · [接触 CSV](../../../results/contact_controller_sim_real/final_short50/contact.csv) · [位置与速度](../../../results/contact_controller_sim_real/final_short50/position_velocity.pdf) · [力与自适应](../../../results/contact_controller_sim_real/final_short50/force_adaptation.pdf) · [关节响应](../../../results/contact_controller_sim_real/final_short50/joints.pdf)
