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

球头工况先读取 `cartesian-fic1-contact.yaml` 中的共用默认值，再应用对应工况的覆盖项。exp020 的两个工况各有独立 YAML，共用同一个场景模板。修改工况默认值时，编辑对应 YAML 后重新启动。使用 `cartesian-fic1-hardware.launch.py` 生成离线实机配置。[exp020 调节配置](../../src/fr3_hmfc/config/cartesian-iac1e2-exp020-regulation.yaml) · [exp020 跟踪配置](../../src/fr3_hmfc/config/cartesian-iac1e2-exp020-tracking.yaml) · [离线配置](fic1-offline-hardware.md)

## 复用控制器

- **一个 ROS 2 插件实现多种控制律。** AC2E2、IAC2E2 和 FIC2 通过 `controller.intrinsic_mode` 选择控制律，共用 `fr3_hmfc/Fic1Controller`、插件描述和球头接触后端。每种控制律有各自同名的 launch 与 YAML，共用源码和插件描述沿用插件的主干名。[共用控制器](../../src/fr3_hmfc/src/cartesian-fic1-contact-controller.cpp)
- **Gazebo 与实机共用控制库。** exp020 跟踪使用 `contact-control-franka` 中的 ROS 2 适配器和 `contact_control_core`。适配器源码归属实机仓库，`fr3_hmfc` 使用工况主干名注册插件描述。工况 YAML 提供 ROS 试验参数、场景和启动默认值。其 `controller.tracking_config` 指向共用的 `.conf`，由该文件提供增益、轨迹时序和限值。启动时保存所选文件的副本，并通过实际使用的 ROS 参数传入副本路径。[CMake 注册](../../src/fr3_hmfc/CMakeLists.txt) · [跟踪指南](../reports/zh-cn/iac1e2-exp020-tracking.md)

## 新增工况或控制器

1. 复用插件时，复制最接近的工况 YAML 和启动文件。两者采用相同主干名，由 YAML 选择控制模式或填写工况覆盖项。
2. 在 `fr3_hmfc` 中实现独立插件时，以工况主干名加 `-controller.cpp` 和 `-controller-plugins.xml`。在 CMake 注册插件并安装目标。启动时选择插件，通过 `write_controller_config` 传入工况的 `controller` 参数，再选用适合工况的场景与接触后端。
3. 在 `on_init` 声明 ROS 参数，在 `on_configure` 读取并检查参数，在 `on_activate` 绑定接口并用实测状态初始化起始参考。`update` 使用缓存参数和同步机器人状态。`on_deactivate` 解除语义状态绑定，由 controller manager 在停用时归还借用的接口。
4. 构建 `fr3_hmfc`，检查启动参数，并使用新的输出目录运行 Gazebo 至完成。核对实际参数、状态、力矩指令和完成标记。在双语工况说明中记录启动命令和验收条件。

[参数读取辅助函数](../../src/fr3_hmfc/include/fr3_hmfc/controller_parameters.hpp) · [CMake 注册](../../src/fr3_hmfc/CMakeLists.txt) · [exp020 共用场景](../reports/zh-cn/iac1-tracking-exp020-model.md)
