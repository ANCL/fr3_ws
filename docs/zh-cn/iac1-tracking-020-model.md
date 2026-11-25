# FR3 IAC1 tracking 020 Gazebo 模型

[English](../iac1-tracking-020-model.md) | [简体中文](iac1-tracking-020-model.md)

本场景从实机 `020.csv` 首帧重建七轴 FR3、夹持工具和接触台面，用于确认初始几何和 ROS 2 接口。完整实验参数见[工况对齐方案](experiment-alignment.md)。

## 快速开始

在已构建的本工作区根目录运行。Gazebo 保持打开，机械臂停在记录的起始姿态。关闭窗口或按 Ctrl+C 退出。

```bash
source scripts/simulation_env.sh
ros2 launch fr3_hmfc iac1_tracking_020.launch.py gui:=true output_dir:="$PWD/results/iac1_tracking_020/model"
```

`gui:=false` 启用无界面模式，启动文件仍会输出展开的 URDF、世界和控制器配置。若在独立工作树构建，可先加载已有工作区的依赖，再构建本包：

```bash
source /home/zichen24/Workspace/fr3_ws/scripts/simulation_env.sh
colcon build --base-paths src/fr3_hmfc --packages-select fr3_hmfc --symlink-install
source install/local_setup.bash
```

## 模型和信号

| 项目 | 实现 |
| --- | --- |
| FR3 | 官方描述的七个转动关节，基座固定在世界原点。关节初态逐项取自 `020.csv` 首帧。 |
| 工具总成 | 法兰连接件、夹爪壳体、两只固定手指、工具杆和蓝色球头。工具止挡距法兰约 **63 mm**，球头直径 **15 mm**，球心距法兰 **235.5 mm**，沿法兰 +Z。 |
| 软件 EE | `fr3_020_software_ee` 位于法兰 +Z **103.4 mm**，球心由 `fr3_020_sphere_center` 单独表示。两者均可通过 TF 读取。 |
| 台面 | 水平上表面位于世界 Z **165 mm**，长 **0.50 m**、宽 **0.45 m**；台面范围为场景近似。球头、工具和台面均有 Gazebo 碰撞形状。 |
| 模型假设 | 把装夹后的工具总成视为刚性体。夹爪与工具杆的外廓和惯量为近似，模型总载荷质量暂取 **0.806 kg**。台面接触使用 Gazebo 碰撞，台面摩擦字段设为零。 |
| 仿真与 ROS | Gazebo 物理步长 **50 μs**，控制管理器更新周期 **1 ms**。标准 `gz_ros2_control` 在 effort 接口空闲时保持初始姿态，广播 `/joint_states`。本场景用于姿态保持与模型核查，IAC1 tracking 接触试验属于后续阶段。 |

[工具 Xacro](../../src/fr3_hmfc/config/fr3_iac1_tracking_020.urdf.xacro) · [首帧关节角与来源哈希](../../src/fr3_hmfc/config/iac1_tracking_020_initial.json) · [台面与场景](../../src/fr3_hmfc/config/iac1_tracking_020.world.sdf) · [启动文件](../../src/fr3_hmfc/launch/iac1_tracking_020.launch.py)

## 验证

用生成的 URDF 和世界文件运行模型核查：

```bash
python3 scripts/iac1_tracking_020_model_check.py results/iac1_tracking_020/model
```

静态核查确认 URDF 转换为 SDF 后保留七个转动关节和直径 **15 mm** 的球面碰撞体。初始球心高度约 **175 mm**，球底到台面间隙 **2.14 mm**，工具杆到台面间隙 **9.19 mm**。软件 EE 的 X/Z 约为 **0.553/0.307 m**，与实机首帧吻合。脚本把转换后的 SDF 和 `model_validation.json` 写入运行目录。

Gazebo 有界面和无界面运行均验证了 `/joint_states` 和两个工具 TF。连续 2 s 仿真时间内，七轴角度相对 020 首帧的最大差为 $5.89\times10^{-8}$ rad，TF 位置分量与静态核查的最大差为 $2.42\times10^{-8}$ m。接口检查确认七个 effort 命令接口均可用。
