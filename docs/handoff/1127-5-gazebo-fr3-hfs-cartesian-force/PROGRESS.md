# HFS 笛卡尔力仿真进度

- 2026-11-27，从干净的 `main` 创建 `codex/gazebo-fr3-hfs-cartesian-force`。
- 现有 HFS 解析后端提供 TCP 三轴力估计、七轴状态、重力补偿和独立的接触反力日志。下一步核对运行时信号和终止阶段。
- 已新增 HFS 力控 launch 和参数文件。它从现有 HFS 初态读取启动姿态，加载原插件，支持自动激活和预录包后激活。
- 原接口试运行中，台面接触力为正，控制器反馈为负，约 4 s 触发 `no_contact`。修正 `Fic1Hardware` 导出的 `fr3_tcp` 力和力矩符号，使其符合 Franka TCP 接口约定。现有语义机器人状态接口继续为 FIC1 等控制器提供环境对机器人反力。下一步重编译并对比前后运行。
- 构建 `fr3_hmfc` 和 `fr3_joint_controller` 通过。修正后默认组在 0.518 s 触碰台面，进入调力阶段，在 0.576 s 触发 `contact_lost`；反力峰值 23.7 N，七轴力矩指令最终归零。将接触丢失阈值降至 0.1 N 的对照组同样失联，在 0.633 s 终止。2 N 保持和计划卸载阶段待验证。
- 有界面一键入口通过 Gazebo 窗口、控制器自动激活与遥测检查。中英报告、图、CSV 和 ROS 包均已生成。默认结果在 `results/gazebo-fr3-hfs-cartesian-force/`，对照结果在 `results/gazebo-fr3-hfs-cartesian-force-threshold-repeat/`。
- 仿真和报告交付已完成，待用户确认是否提交开发分支。
