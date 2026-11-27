# 双仓回滚进度

- 更新日期为 2026-11-27。
- 两个回滚分支均已通过验收。
- 回滚前 `fr3_ws` 的 `main` 为 `6afe356`，独立实机项目的 `main` 为 `4773383`，子模块 `main` 为 `155a80b`。三个 Git 恢复点均保存在 `refs/rollback-backup/2026-11-27/pre-rollback`。
- `fr3_ws` 撤销了版本同步、实机项目子模块和共享跟踪入口。保留了 exp020 命名、原静止调节修正、AC2E2、IAC2E2 和 FIC2 工况及其他任务成果。依赖共享跟踪入口的后续修正可从恢复点取回。
- 独立 `contact-control-franka` 通过 `28923cb` 撤销 `4773383`。Git 对比确认跟踪文件与 `c8ab858` 一致，原有未跟踪文件也已保留。所有独立目标均用 libfranka 0.18.2 编译通过。
- 子模块 bundle、旧构建目录和本对话的专用结果与日志存放在 `/home/zichen24/Workspace/fr3_ws-rollback-2026-11-27.I0Ym5R/`。已验证可从 bundle 恢复 `155a80b` 和后续跟踪修正 `860f56e`。
- `fr3_ws` 干净构建通过，共 19 个包。FIC1 控制器、仿真硬件、exp020 调节控制器和 Franka Gazebo 硬件插件均解析到工作区的 libfranka 0.20.5。
- 在默认 50 µs 步长下，球头 FIC1 完成 36 s，exp020 静止调节完成 12 s，AC2E2 和 IAC2E2 均完成 8 s。四项均通过验收，数据和逐项报告见 `results/rollback_contact_control/summary.json`。
