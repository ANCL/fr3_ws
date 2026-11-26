# 笛卡尔控制器开发

[English](../controllers.md) | [简体中文](controllers.md)

从工作空间根目录运行。以下命令启动球头 IAC1E2，记录完成后保留 Gazebo 窗口。

```bash
source scripts/simulation_env.sh
ros2 launch fr3_hmfc cartesian-iac1e2-sphere.launch.py gui:=true output_dir:="$PWD/results/iac1e2_gui"
```

## 工况与参数

每个工况在 [launch](../../src/fr3_hmfc/launch/) 中提供 `cartesian-<控制器代号>-<工况名>.launch.py`，在 [config](../../src/fr3_hmfc/config/) 中提供同名 YAML。可用入口见[仿真目录](README.md#仿真文档)。

- `controller` 保存增益、轨迹参考、启动过渡、自适应和运行限值等 ROS 参数。浮点数保留小数点，例如 `25.0`。AC1E2 由运动增益计算自适应律中的极点，要求运动环极点为实数。
- `scene` 保存物理步长、初态和接触模型参数。`q_initial_rad` 按关节顺序给出七个角度。标准球头场景用该姿态作为关节 2、4 初始逆运动学的起点。工具几何由 Xacro 定义，exp020 台面几何由 SDF 定义。
- `launch` 保存 `gui`、`output_dir` 等默认值。用 `--show-args` 查看可从命令行覆盖的参数。启动时把实际使用的 `*_controllers.yaml` 与 URDF、仿真结果一起写入运行目录。

球头工况先读取 `cartesian-fic1-contact.yaml` 中的共用默认值，再读取对应工况的覆盖项。调整单个工况时，编辑对应 YAML 后重新启动。exp020 力调节使用独立 YAML 与共用的 exp020 场景。离线实机配置由独立的 `cartesian-fic1-hardware.launch.py` 生成。[共用控制器](../../src/fr3_hmfc/src/cartesian-fic1-contact-controller.cpp) · [exp020 控制器](../../src/fr3_hmfc/src/cartesian-iac1e2-exp020-regulation-controller.cpp) · [离线配置](fic1-offline-hardware.md)

## 新增工况或控制器

1. 复用现有控制律新增球头工况时，复制最接近的工况 YAML 和启动文件。两者采用相同的主干名，让启动入口引用该主干名，再填写该工况需要覆盖的参数。
2. 实现新控制律时，使用相同主干名加 `-controller.cpp` 和 `-controller-plugins.xml`。在 CMake 注册插件并安装目标。在启动逻辑中选择该插件，通过 `write_controller_config` 传入 `controller` 参数，再选用适合工况的场景与接触后端。
3. 在 `on_init` 声明 ROS 参数，在 `on_configure` 读取并检查参数，在 `on_activate` 绑定接口并初始化参考状态。`update` 使用缓存参数和同步机器人状态。`on_deactivate` 释放状态接口和力矩指令。
4. 构建 `fr3_hmfc`，检查启动参数，并使用新的输出目录运行 Gazebo 至完成。核对实际参数、状态、力矩指令和完成标记。在双语工况说明中记录启动命令和验收条件。

[参数读取辅助函数](../../src/fr3_hmfc/include/fr3_hmfc/controller_parameters.hpp) · [CMake 注册](../../src/fr3_hmfc/CMakeLists.txt) · [exp020 共用场景](../reports/zh-cn/iac1-tracking-exp020-model.md)
