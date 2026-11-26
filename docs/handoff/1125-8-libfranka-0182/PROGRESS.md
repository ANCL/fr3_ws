# 仿真 libfranka 版本对齐进度

- 当前状态：验证完成
- 最后更新：2026-11-25

## 已完成及验证

- 检查初始 `fr3_ws` 工作区为干净状态；已创建 `codex/libfranka-0182`。
- 实机 README 记录 `0.18.2`。`franka_ros2` 3.6.1 的官方依赖要求为至少 `0.20.4`。官方 `franka_ros2` 3.1.1 支持 `0.18.2`，其 Gazebo 插件使用另一套模型接口。
- 已将 `libfranka` 子模块切到 `b909130`，嵌套 `common` 切到 `d96c221`。官方 `0.18.2` 已在本机 Jazzy 的 Pinocchio 4.1.0 环境中独立编译，产物文件为 `libfranka.so.0.18.2`。
- `scripts/build.sh` 从当前 `franka_ros2` 提交生成源码副本，再应用 `config/franka_ros2-libfranka-0.18.2.patch`。补丁保留现有 Gazebo 状态与模型接口，并让 ROS 2 实机 PTP 动作在启动前返回明确错误，避免旧版反馈接口与 ros2_control 同时读取控制连接。
- 旧 `build/` 和 `install/` 已移至 `.cache/libfranka-0.20.5.rLUGsE/`。新工作区通过 `scripts/build.sh` 干净重建，19 个包完成。干净重建和增量重建日志分别位于 `evidence/libfranka-0182-clean-build.txt` 和 `evidence/libfranka-0182-incremental-build.txt`。
- `ldd` 验证 Gazebo 后端、Franka 硬件和语义组件、FIC1 与 IAC1E2 020 插件均解析至工作区的 `libfranka.so.0.18.2`。181 个 MATLAB 对照点通过，最大绝对差 `4.62e-13`。控制器离线检查和 PTP 启动前返回错误的离线检查也通过。
- 默认沙箱限制 ROS 2 和 Gazebo 的本机套接字及用户目录锁文件。改用本机回环、独立 `ROS_HOME` 重跑后，两组控制器均成功激活并开始写入采样。
- 检查两个运行中的 Gazebo 进程映射，均加载工作区的 `libfranka.so.0.18.2`。球头 FIC1 和 IAC1E2 均以 `50 µs` 物理步长完整运行 `36 s`，各记录 `36001` 个样本并通过现有验收。
- IAC1E2 延用 `hmfc/results/iac1e2_fr3_20deg/iac1e2_ode.csv` 作为 MATLAB 参考。位置在 8 s 后的最大差为 `15.6 µm`，接触力在 2 s 后的最大差为 `0.0503 N`，通过阈值。仿真数据和摘要见 `results/libfranka_0182_regression/`。
- 已同步更新中英文 README。验证范围为本机仿真和离线控制器检查。

## 版本控制

- 用户已确认提交改动、合并到本地 `main` 并删除开发分支。
