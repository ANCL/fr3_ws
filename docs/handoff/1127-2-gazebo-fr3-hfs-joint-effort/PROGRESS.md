# 进度

- 2026-11-27，已从干净的 `main` 创建 `codex/gazebo-fr3-hfs-joint-effort`。
- 已核对控制器。第 2 关节执行 6 s 平滑往返，其余关节保持激活位置。控制器将 Pinocchio 重力设为零，计划使用 HFS 解析接触后端继承 Franka Gazebo 重力补偿。
- 已添加独立的控制器 YAML，并成功重建安装 `fr3_hmfc`。使用原有 HFS launch 和解析接触选项执行无界面仿真。
- `JointEffortController` 成功激活并占用全部七个力矩接口。记录 8.04 s 仿真时间，含完整 6 s 往返参考和随后的保持段。第 2 关节运动段位置 RMSE 为 0.375°，峰值实际位移为 1.23°。球头法向反力峰值为 10.3 N，来自解析接触模型。
- `results/gazebo-fr3-hfs-joint-effort/` 保留 SQLite ROS 包、CSV、启动日志和 `validation.json`。验收和绘图由 `scripts/gazebo_fr3_hfs_joint_effort_report.py` 执行，双语报告和 README 入口已完成。
- 仿真与报告已完成。使用解析接触与 Franka Gazebo 重力补偿，控制器子模块为 `85b3147`。用户已确认本地提交，暂不推送。
