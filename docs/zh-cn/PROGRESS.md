# FR3 部署进度

[English](../../PROGRESS.md)

- 状态：已完成，单臂基础仿真阶段 A–D 验收通过。
- 更新：2026-11-19（America/Edmonton）。
- 入口：[README](README.md)、[接口](../reports/zh-cn/INTERFACES.md)、[计划](PLAN.md)。

## 已完成及验证
- A：审查 Ubuntu 24.04.5 amd64、Jazzy、Harmonic gz-sim 8.15.0、GCC 13.3.0、CMake 3.28.3、工具和软件源；ROS CLI 可用，复用已有环境，未修改全局配置或其他工作区。
- B：官方 franka_ros2 jazzy 3.6.1，commit 8c946641bdedaf20c35604d8bc5a809117e4ed6c；description 2.9.0、libfranka 0.20.5、ros2_control 4.50.0、gz_ros2_control 1.2.20、自带 realtime_tools 3.10.1。完整 commit 见 evidence/sources.repos。用户安装审查后的 apt 依赖，预演新增 127、升级 0、删除 0；选定闭包 rosdep 检查通过。
- B：`./scripts/build.sh` 的 19 包全部通过；官方库需要 MoveIt core/messages 编译依赖，未启动规划运行时；并行度和包选择已记录。
- C：修正后的官方展示激活关节状态广播器；未经修改的官方关节阻抗示例激活，七个力矩命令已占用。已检查 Gazebo/RViz 窗口并保存截图；20 s 墙钟 / 17.3 s 仿真内约 1.72e4 组有限状态，运动有界，TF 有效，断言通过。
- D：官方模型/状态广播器激活；52 组模型输出的维度、有限值、惯性对称正定及姿态矩阵断言通过，最小惯性特征值 1.13e-4。
- D：零命令力矩下，世界重力开启，8 s 墙钟 / 5.84 s 仿真的保持断言通过，无坠落，漂移可忽略；模型位姿与 TF 一致，官方语义状态接口可读。
- D：仅向仿真 link7 施加世界 +Z 30 N，基系 Z 估计中位数 −30.0 N；O=fr3_link0、K=fr3_link8，力/力矩坐标旋转通过。无负载估计力模长 0.0615 N；已清除外力，清除后残差 <1 N。
- 使用独立 ROS domain 83、localhost 发现及 GZ_PARTITION=fr3_ws_baseline；日志在工作区。全部验收仿真已停止。

## 失败、修复与限制
- 普通沙箱 DNS/sudo 不可用；限定范围联网后下载源码；主机 sudo 需密码，用户直接完成依赖安装。
- 首次完整构建缺测试辅助包前缀，补回官方辅助包；第二次缺无关移动/传感器/Desk 包前缀，在发现阶段忽略这些包；两次失败日志保留，最终 19 包通过。
- 原始展示加载纯描述 URDF，无 Gazebo 控制插件，控制器服务不可用；最小补丁改仿真入口、固定坐标系并删除重复关节发布器。补丁保存在 patches/0001-visualization-gazebo-model.patch，语法/URDF 结构/运行验证通过；其他上游源码未改。根目录不是 Git 仓库，未创建部署提交。
- 最初要求时间戳严格唯一的断言失败；单发布者诊断发现重复时钟时间戳。最终断言检查时间戳不倒退、时间确实推进和间隔有界，并记录重复。阻抗中位间隔 1 ms、最大间隔 19 ms，仿真/墙钟比 0.842；1 ms 步长和 1000 Hz 配置不代表硬实时验证。
- 初次截图工具在窗口退出后阻塞，仅停止自己启动的该工具，随后使用有超时的命令成功截图；未清理其他进程。
- 现有警告：IMU 跳过、弃用 API/插件别名、组件统计不可用及 EGL 回退。运行阶段没有阻断验收的 ERROR；Gazebo 关闭曾升级至 SIGTERM，日志保留，不能称为完全优雅退出。
- Franka tau_J 是模型 g+c，区别于 Gazebo 传递力矩；期望/命令状态及安全/通信标志有默认值。后端已加重力，控制器不得重复补偿。
- 当前外力采用反作用符号，实机等价性未证实；TCP 标量接口为仿真新增，估计值不是接触力真值。
- 完整上游测试、长时运行、实机、实时/安全行为、非单位工具和标定接触动力学未测。未开发 HMFC。

## 文件与证据
双语 README/PLAN/PROGRESS、双语接口文档；dependencies.repos；scripts/ 下构建、环境和只读验收脚本；evidence/ 下构建/审查/启动/控制器日志、commit、原始 JSON、URDF 和 GUI 截图。原始证据为复现保留完整精度，叙述量至多三位有效数字。patches/ 下补丁是唯一上游修改，AGENTS.md 未改。

## 下一步
部署无剩余动作，等待独立 HMFC 任务。后续先确定力符号、参考系、力矩/状态语义和工具/负载假设，验收接口契约后再接入控制器。按 README 的命令及 `source scripts/simulation_env.sh` 可重启基础平台。
- 最终进程审查发现 launch 退出后遗留一个 Gazebo 子进程；核对其工作区专用分区后，仅终止该 PID。只清理自己生成的 ros2controlcli 未跟踪字节码。上游最终差异仅展示 launch：新增 4 行、删除 14 行；git diff --check 通过。
- 最终核验：该 Gazebo PID 已消失；独立域 `ros2 node list --no-daemon --spin-time 1` 无节点（evidence/final-node-list.txt）。部署完成且已停止。
