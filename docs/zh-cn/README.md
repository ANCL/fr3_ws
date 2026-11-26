# Franka FR3 — ROS 2 / Gazebo 运动与力控制

[English](../../README.md) | [简体中文](README.md)

## 项目概述

本工作空间使用 ROS 2 Jazzy、Gazebo Harmonic 和官方 Franka 模型，在装有球头工具的 FR3 上验证 [TCST26-1104 控制器](../../../hmfc/docs/zh-cn/TCST26-1104.md)。工况覆盖轨迹跟踪、法向估计、力反馈和静止力调节。

## 快速开始

在工作空间根目录初始化固定版本的子模块、构建并运行默认的 FIC1 仿真。

如果工作区此前用 libfranka 0.20.5 构建过，请先移走已有的 `build/` 和 `install/` 目录，再用 0.18.2 重新构建。

```bash
git submodule update --init --recursive
./scripts/build.sh
source scripts/simulation_env.sh
python3 scripts/fic1_run.py --output results/fic1_sphere_repeat
```

运行器记录 36 s 后关闭 Gazebo。每次运行请选择新的输出目录。如需在记录结束后保留 Gazebo 窗口，可直接启动。

```bash
ros2 launch fr3_hmfc cartesian-fic1-sphere.launch.py gui:=true output_dir:="$PWD/results/fic1_sphere_gui"
```

### 实机项目编译检查

构建仿真后，可在工作空间根目录单独运行此检查。它使用工作空间安装的 libfranka 0.18.2，将实机程序编译到 `build/contact-control-franka/`。在实验机上部署时，按实机仓库的构建说明操作。 [实机构建说明](https://github.com/zichen929/contact-control-franka/blob/main/README.md#build-and-run)

```bash
git submodule update --init -- src/contact-control-franka
./scripts/check_contact_control_franka_build.sh
```

## 项目结构

| 路径 | 内容 |
| --- | --- |
| [src/fr3_hmfc](../../src/fr3_hmfc/) | 控制器、Gazebo 适配器和启动入口 |
| [src/fr3_hmfc/config](../../src/fr3_hmfc/config/) | 工况 YAML、机器人描述和场景 |
| [src/contact-control-franka](../../src/contact-control-franka) | 独立构建的 FR3 实机项目 |
| [config](../../config/) | 构建选用的功能包 |
| [scripts](../../scripts/) | 构建、批量运行、验证和绘图 |
| [docs/reports](../reports/zh-cn/) | 中文仿真指南和验证报告 |
| [docs/figures](../figures/)、[docs/handoff](../handoff/) | 图表和任务记录 |
| `results/`、`evidence/` | 本地运行数据、构建和验证日志 |

## 仿真文档

加载工作空间环境后，使用 `ros2 launch fr3_hmfc <启动文件>` 启动。FIC2、AC2E2 和 IAC2E2 的默认工况记录 8 s，其余标准轨迹工况记录 36 s。exp020 静止调节记录 12 s，共用控制器跟踪记录寻面过程和接触确认后的 12 s。

| 工况 | 启动文件 | 指南 |
| --- | --- | --- |
| FIC1 | `cartesian-fic1-sphere.launch.py` | [轨迹跟踪与接触](../reports/zh-cn/sphere-tool.md) |
| FIC1 直接力反馈 | `cartesian-fic1-sphere-force-feedback.launch.py` | [配对对照](../reports/zh-cn/ac1e2-iac1e2-comparison.md) |
| FIC2A3 | `cartesian-fic2a3-sphere.launch.py` | [内禀位置与俯仰跟踪](../reports/zh-cn/fic2a3-fr3-20deg.md) |
| IAC1 | `cartesian-iac1-sphere.launch.py` | [−20° 初始误差下的法向估计](../reports/zh-cn/iac1-fr3-20deg.md) |
| AC2E2 | `cartesian-ac2e2-sphere.launch.py` | [内禀参考与切向误差投影](../reports/zh-cn/ac2e2-fr3.md) |
| IAC2E2 | `cartesian-iac2e2-sphere.launch.py` | [内禀参考与动量修正](../reports/zh-cn/iac2e2-fr3.md) |
| FIC2 | `cartesian-fic2-sphere.launch.py` | [全信息基准与配对结果](../reports/zh-cn/ac2e2-iac2e2-comparison.md) |
| AC1E2 | `cartesian-ac1e2-sphere.launch.py` | [0° 和 −20° 轨迹跟踪](../reports/zh-cn/ac1e2-fr3.md) |
| IAC1E2 轨迹跟踪 | `cartesian-iac1e2-sphere.launch.py` | [0° 和 −20° 轨迹跟踪](../reports/zh-cn/iac1e2-fr3-20deg.md) |
| IAC1E2 exp020 静止力调节 | `cartesian-iac1e2-exp020-regulation.launch.py` | [法向力调节](../reports/zh-cn/iac1e2-exp020-regulation.md) · [摩擦与扰动](../reports/zh-cn/iac1e2-exp020-friction.md) |
| IAC1E2 exp020 共用控制器跟踪 | `cartesian-iac1e2-exp020-tracking.launch.py` | [contact-control-franka 跟踪控制器](../reports/zh-cn/iac1e2-exp020-tracking.md) |
| 标准球头预览 | `sphere_preview.launch.py` | [检查球头和连接杆](../reports/zh-cn/sphere-tool.md#运行方式与输出) |
| exp020 场景预览与模板 | `fr3_exp020_template.launch.py` | [模型与模板复用](../reports/zh-cn/iac1-tracking-exp020-model.md) |

## 仿真结果

AC2E2 和 IAC2E2 共用 FIC2 准备段和力环。15° 与 100 mm 跟踪工况记录 16 s。 [Gazebo 配对试验](../reports/zh-cn/ac2e2-iac2e2-comparison.md)

FIC2、AC2E2、IAC2E2、exp020 无摩擦调节与摩擦扰动调节，以及 exp020 的零位移与正 X 向 10 mm 跟踪，均通过默认 50 µs 步长的回归验收。[回归结果](../../results/controller_compliance_50us/)

各工况指南链接原始数据、验收指标、曲线和回放。对照报告给出相应参考模型的数值结果与验收阈值。 [AC1E2 与 IAC1E2 配对结果](../reports/zh-cn/ac1e2-iac1e2-comparison.md) · [IAC1E2 Gazebo 与 MATLAB 平面 ODE 对照](../reports/zh-cn/iac1e2-gazebo-matlab.md)

切换到 libfranka 0.18.2 后，FIC1 和 IAC1E2 球头工况均完成 36 s 仿真，并通过 50 µs 物理步长下的现有 Gazebo 验收。IAC1E2 也通过了与现有 MATLAB ODE 参考结果的对照。

## 项目文档

- [控制器配置与开发](controllers.md)
- [FIC1 离线实机配置](fic1-offline-hardware.md)
- [MATLAB 工作空间](../../../hmfc/README.md)
- [历史双轴基准](../reports/zh-cn/fic1-fr3-20deg.md) · [历史基础平台接口](../reports/zh-cn/INTERFACES.md)

工作区使用 Ubuntu 24.04.5 LTS、ROS 2 Jazzy、Gazebo Harmonic 8.15.0、franka_ros2 3.6.1、franka_description 2.9.0、libfranka 0.18.2、ros2_control 4.50.0 和 gz_ros2_control 1.2.20。`scripts/build.sh` 在生成的 franka_ros2 源码副本上应用兼容补丁，使 Gazebo 在 libfranka 0.18.2 下继续提供机器人模型和状态接口。此构建中的 ROS 2 实机点到点动作会在启动运动前报错，因为 libfranka 0.18.2 的动作反馈接口无法使用 ros2_control 缓存的机器人状态。 [构建脚本](../../scripts/build.sh) · [兼容补丁](../../config/franka_ros2-libfranka-0.18.2.patch)

历史快照保留了使用 libfranka 0.20.5 时的部署记录。 [源码版本](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/evidence/sources.repos) · [软件包版本](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/evidence/key-packages.txt) · [APT 依赖](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/evidence/required-apt-packages.txt)

```bash
git restore --source=477cb60ae1ee4105173be87454563f52228ca5e3 --worktree -- results evidence patches
```
