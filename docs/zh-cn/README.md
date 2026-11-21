# Franka FR3 仿真基线

[English](../../README.md)

2026-11-19（America/Edmonton）已完成阶段 A–D：单台无夹爪 FR3、官方关节阻抗示例、Gazebo/RViz GUI、无头重力保持及模型/状态接口验证。此结论限于仿真基础平台，不代表实机实时性通过。参见[接口说明](INTERFACES.md)、[计划](PLAN.md)和[进度](PROGRESS.md)。

## 启动

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
ros2 launch franka_gazebo_bringup visualize_franka_robot.launch.py
# 先停止前一个仿真，再运行阻抗示例。
ros2 launch franka_gazebo_bringup gazebo_franka_arm_example_controller.launch.py controller:=joint_impedance_example_controller
```

无头运行时，在控制器 launch 后追加 `rviz:=false 'gz_args:=-r -s empty.sdf'`。环境脚本使用 ROS domain 83、localhost 发现、工作区专用 Gazebo 分区及日志目录，只改变当前终端环境。验收启动的仿真已停止。

## 版本与安装

| 组件 | 实际版本 |
|---|---|
| Ubuntu / 架构 | 24.04.5 LTS / x86_64 |
| ROS / Gazebo | Jazzy / Harmonic，gz-sim 8.15.0 |
| franka_ros2 | 3.6.1，local/fr3-simulation，`9b2f3c767d5efe6aee3f86138f0d08262a9ba994` |
| franka_description | 2.9.0 |
| libfranka | 0.20.5 |
| ros2_control / gz_ros2_control | 4.50.0 / 1.2.20，官方 jazzy 分支 |
| realtime_tools | 3.10.1，franka_ros2 自带源码 |
| Pinocchio / ros_gz | 4.1.0 / 1.0.25 |
| GCC / CMake | 13.3.0 / 3.28.3 |

全部依赖 commit 见 [sources.repos](../../evidence/sources.repos)，二进制包版本见 [key-packages.txt](../../evidence/key-packages.txt)。版本标识和源码 ID 保留完整精度。

复用了已有 ROS/Gazebo 和构建工具。用户执行了审查后的 apt 安装清单；预演为新增 127 包、升级 0、删除 0。按官方清单导入四项必要源码依赖，不导入移动底盘、夹爪和摄像头专用仓库。官方示例库编译要求 MoveIt core/messages，运行不启动规划服务。

```bash
sudo apt-get install --no-install-recommends $(cat evidence/required-apt-packages.txt)
./scripts/build.sh
```

构建选择 19 个必要/辅助包，忽略无关移动底盘、传感器及 Desk 包；限制两个并行工作进程，每个最多两个编译任务。官方 ros2_control 和自带 realtime_tools 覆盖已安装的 ROS 下层包，此确切组合已做运行验证。除下面的展示补丁外，上游源码未改动。工作区根目录已初始化为 Git 仓库；构建产物、临时文件和本地智能体配置由 `.gitignore` 排除。

五个上游仓库作为 Git 子模块，分别位于 `src/franka_ros2`、`src/franka_description`、`src/libfranka`、`src/gz_ros2_control` 和 `src/ros2_control`，提交版本固定为 [sources.repos](../../evidence/sources.repos) 中的记录。`libfranka/common` 是已有的嵌套子模块。首次克隆后，初始化源码：

```bash
git submodule update --init --recursive
```

展示补丁已提交到 `franka_ros2` 的本地分支 `local/fr3-simulation`，其上游基点为 `8c946641bdedaf20c35604d8bc5a809117e4ed6c`。在其他机器检出时，应先将此提交发布到可访问的派生仓库，并更新子模块 URL，再初始化子模块。franka_ros2 从 `src/` 移至 `src/franka_ros2/` 后，已于 2026-11-21 清理旧构建目录并重新编译，19 个选定包全部通过，用时 204 s。新安装包路径、三个共享库加载、七关节力矩命令 URDF、源码路径及两个 launch 参数列表均通过[安装检查](../../evidence/rebuild-validation.txt)。launch 参数输出分别保存在[展示入口记录](../../evidence/rebuild-visualization-launch-args.txt)和[关节阻抗入口记录](../../evidence/rebuild-controller-launch-args.txt)中。下方动态仿真测量结果来自 2026-11-19 基线。

## 必要补丁

原始展示 launch 加载纯描述 URDF，模型生成后没有 Gazebo 控制插件，控制器服务一直不可用。[保存的补丁](../../patches/0001-visualization-gazebo-model.patch)改用官方仿真 URDF、将 RViz 固定系设为 `world`，并移除会重复发布仿真关节状态的 joint_state_publisher。已验证语法、生成 URDF 结构及运行时控制器激活。官方阻抗 launch 和控制律源码未修改。

## 实际验证结果

| 检查 | 结果与证据 |
|---|---|
| 环境/依赖 | ROS CLI 可用，官方 Noble 软件源存在；选定依赖闭包 `rosdep check` 通过 |
| 构建 | 2026-11-21 全量重新编译：19 个包全部通过，用时 204 s；[最终日志](../../evidence/build.txt)；两次早期包选择失败保存在 `evidence/build-attempt-*.txt` |
| 修正后的展示 | 模型生成，关节状态广播器激活；原始和修正日志均保留 |
| 官方关节阻抗 | 控制器 active，七个 effort 命令已占用；20 s 墙钟 / 17.3 s 仿真；$1.72\times10^4$ 组有限状态；关节 4/5 运动范围 0.811/0.746 rad，最大速度 0.544 rad/s；[断言报告](../../evidence/impedance.json) |
| GUI 与 TF | Gazebo 可见 FR3；RViz 全局与模型状态 OK；world 到法兰 TF 有效；[Gazebo](../../evidence/impedance-gazebo.png)、[RViz](../../evidence/impedance-rviz.png) |
| 重力保持 | 官方零命令控制器，世界重力开启；8 s 墙钟 / 5.84 s 仿真，关节漂移可忽略；[报告](../../evidence/gravity-hold.json) |
| 动力学 | 官方语义模型控制器输出 52 组有限 $M$、$c$、$g$、位姿和 Jacobian；$M$ 对称正定，最小特征值 $1.13\times10^{-4}$；[报告](../../evidence/model-validation.json) |
| Franka 状态/坐标系 | 官方广播器激活；状态有限、仿真时间推进；静止模型末端位姿与 TF 一致 |
| 外力估计 | 施加世界系 +Z 30 N，基系 Z 估计中位数 −30.0 N；无负载力模长 0.0615 N；O→K 力/力矩旋转通过，已清除外力；[报告](../../evidence/wrench-validation.json) |

阻抗示例运行时，可在另一个 source 了相同环境的终端执行只读验证：

```bash
python3 scripts/verify_joint_states.py --duration 20 --mode impedance --output evidence/impedance.json
```

`sample_robot_state.py` 需要官方 Franka 状态广播器；`verify_model.py` 检查官方模型控制器日志；`verify_wrench.py` 检查保存的已知外力实验。上述断言已用实际运行/保存证据执行。未运行完整上游单元/回归测试或可选机器人配置。

## 遗留问题与下一阶段

- 物理步长 1 ms，控制器配置为仿真时间 1000 Hz。关节时间戳可重复；阻抗采样的中位间隔 1 ms、最大间隔 19 ms，仿真/墙钟比约 0.842。不据此声称硬实时或持续 1 kHz 话题交付。
- 后端叠加重力，控制器命令必须排除重力。合成 Franka `tau_J` 是模型 $g+c$，不同于 Gazebo 传递力矩；期望状态及通信/安全标志含仿真默认值。
- 当前外力估计采用反作用符号，与施加推力相反；六个 TCP 标量接口为仿真新增。不能假设实机符号相同，不能将残差估计等同接触力真值。
- 非关键启动警告包含 IMU 跳过、弃用 API/插件别名和组件统计不可用；GUI 有 EGL 回退警告。运行阶段没有阻断验收的 ERROR。关闭 Gazebo 时 launch 曾升级为 SIGTERM；相关退出 ERROR 已保留，验收进程已停止。
- 实机、实时/安全限幅、长时稳定性、非单位工具变换和标定接触模型尚未验证。

部署在此结束，不开发 HMFC。后续单独授权的最小任务应先根据[接口说明](INTERFACES.md)确定 HMFC 坐标系、外力符号和力矩/状态需求，并在接入控制器前验收这些约定。

官方依据：[Franka jazzy 安装](https://github.com/frankarobotics/franka_ros2/tree/jazzy)、[Gazebo/ROS 兼容表](https://gazebosim.org/docs/harmonic/ros_installation/)、[libfranka 力矩命令约定](https://github.com/frankarobotics/libfranka/blob/0.20.5/include/franka/control_types.h)。
