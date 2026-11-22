# FR3 固定球形接触工具：模型预览

[English](../sphere-tool.md) | [简体中文](sphere-tool.md)

本工具为七轴 [FIC1 离线实机适配实验](fic1-offline-hardware.md)准备球面与平面接触工况。当前审核阶段提供刚性工具模型与 Gazebo 静态预览，用户审核安装几何后进入接触实验。位置采用机器人基坐标系；安装方向采用法兰局部 $+Z$。

## 快速开始

当前工作空间已完成包构建。使用独立 ROS/Gazebo 分区打开预览：

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
export ROS_DOMAIN_ID=86 GZ_PARTITION=fr3_sphere_preview
ros2 launch fr3_hmfc sphere_preview.launch.py gui:=true output_dir:="$PWD/results/sphere_preview_manual"
```

Gazebo 显示官方 FR3、银色连接杆以及固定在法兰上的铜色球头。使用鼠标旋转视角并缩放至工具附近。窗口持续打开，在启动终端按 `Ctrl+C` 结束。同一分区中已有预览时，先停止再重新启动。生成文件保存在所选输出目录。

## 运行方式

预览采用已安装的 ROS 2 Jazzy / Gazebo Harmonic 和既有七轴 FIC1 初始关节配置。七个关节角写入独立预览 URDF 的固定变换；可复用的机器人 URDF 保留七个转动关节。该静态几何检查独立运行，界面网格作为可视参考。

设置 `gui:=false` 可执行无界面导入检查。预览输出 `sphere_robot.urdf`（可动模型）、`sphere_preview.urdf`（冻结模型）和 `sphere_preview.sdf`（世界）。机器人状态发布器通过 `/tf_static` 提供固定变换树。

## 机器人与工具模型

| 项目 | 实现 |
| --- | --- |
| 机器人 | 官方 FR3 描述，无夹爪 |
| 安装 | `fr3_link8` → `fr3_tool_stem` → `fr3_tool_ball` 固定连接链 |
| 球头 | 半径 20 mm；球心沿法兰局部 $+Z$ 偏置 80 mm |
| 连接杆 | 半径 8 mm；长度 70 mm；与球体重叠 10 mm |
| 工具伸出 | 法兰至球面最远端 100 mm |
| 质量 | 球头 0.100 kg；连接杆 0.050 kg；合计 0.150 kg |
| 惯量 | 均匀实心球和圆柱各自质心处的解析惯量 |
| 几何 | 一致的可视与碰撞基本几何体；刚性固定关节 |
| 初态腕部间隙 | 官方 link7 碰撞网格高于球面水平切平面 11.4 mm |

尺寸与质量采用仿真设计值。项目自有 [Xacro 包装文件](../../src/fr3_hmfc/config/fr3_sphere.urdf.xacro)复用已安装的官方机器人。Gazebo 使用标准 [URDF 到 SDF 导入流程](https://gazebosim.org/docs/harmonic/spawn_urdf/)加载模型。转换保留工具几何，并将其惯性贡献合并到末端活动连杆。

## 接触机制与控制器接入

下一阶段采用球心作为 TCP。对于法向向上的水平平面，球面接触点满足 $p_c=p_b-rn$，其中 $p_b$ 为球心、$r$ 为球半径。法向反力作用线通过球心。独立七轴 FIC1 球头工况将同步更新 TCP 运动学、雅可比、工具载荷与初始预载。既有实验提供控制器架构、物理时间适配器和单侧无摩擦弹簧阻尼接触机制。

完整轨迹将检查跟踪、接触力、工具与腕部间隙、关节限值及时间一致性。本任务独立评估新增工具工况。

## 参数、构建与配置生效

| 源文件 | 功能 |
| --- | --- |
| [fr3_sphere.urdf.xacro](../../src/fr3_hmfc/config/fr3_sphere.urdf.xacro) | 工具尺寸、质量、惯量及可视/碰撞基本几何体 |
| [sphere_preview.launch.py](../../src/fr3_hmfc/launch/sphere_preview.launch.py) | 静态姿态、相机、Gazebo 世界、模型生成与变换发布 |
| [fic1_parameters.json](../../src/fr3_hmfc/config/fic1_parameters.json) | 既有初始关节配置 |
| [sphere_tool_check.py](../../scripts/sphere_tool_check.py) | 几何、惯量、姿态、腕部间隙和 SDF 导入检查 |

使用完整构建脚本初始化工作空间后，可单独重建项目包：

```bash
source scripts/simulation_env.sh
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install --packages-select fr3_hmfc --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
```

既有[完整构建脚本](../../scripts/build.sh)用于初始化工作空间全部选定包。采用符号链接安装时，修改 Xacro 或 launch 后重新启动即可生效。

## 验证内容与结果

包构建通过；`check_urdf`、Python 编译、无界面导入和 Gazebo 图形界面模型生成均通过。[检查脚本](../../scripts/sphere_tool_check.py)验证七个活动关节、固定工具连接、解析惯量、基本几何体一致性、静态模型全部连杆姿态保持、初态末端碰撞网格间隙，以及 SDF 合并后的工具质量。实际 Gazebo 场景包含球头和连接杆可视几何，球半径符合配置。

```bash
source scripts/simulation_env.sh
python3 scripts/sphere_tool_check.py --preview results/sphere_preview_manual
```

脚本在生成 URDF 的同一目录保存 `sphere_validation.json` 和转换后的 SDF。已执行检查使用 [results/sphere_preview_review](../../results/sphere_preview_review/)，实际场景响应保存为 `scene.pbtxt`。这些本地输出遵循工作空间忽略结果目录的约定。几何审核通过后开展完整接触控制验证。

## 模型预览

![Gazebo 中安装固定球头的 FR3](../figures/sphere_tool/gazebo_preview.png)

图为官方机器人与工具的实际 Gazebo 预览。[中文任务交接](../handoff/1121-4-fr3-spherical-tool/PROGRESS.md)记录实现与当前审核节点。
