# FIC1 离线实机配置

[English](../fic1-offline-hardware.md) | [简体中文](fic1-offline-hardware.md)

在已构建的工作空间根目录生成 FR3 机器人描述和 ros2_control 参数，用于离线检查。

```bash
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-fic1-hardware.launch.py output_dir:="$PWD/results/fic1_hardware_config"
```

启动项默认使用 `connect:=false`，生成 `fic1_robot.urdf`、`fic1_model.urdf` 和 `fic1_controllers.yaml`。配置采用官方 `FrankaHardwareInterface` 和与 Gazebo 共用的 `Fic1Controller` 插件。接口包含关节位置、速度和力矩、机器人时钟和模型状态快照，以及去重力力矩指令。实机实验需要标定 TCP 与负载、测量接触预载，并核对任务参考。[实机配置](../../src/fr3_hmfc/config/cartesian-fic1-hardware.yaml) · [控制器默认设置](../../src/fr3_hmfc/config/cartesian-fic1-contact.yaml)

当前 Gazebo 仿真均使用球头工具。早期法兰接触实验和接口检查可查阅[历史 FIC1 报告](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/docs/zh-cn/fic1-offline-hardware.md)。[当前 FIC1 仿真](../reports/zh-cn/sphere-tool.md) · [控制器开发](controllers.md)
