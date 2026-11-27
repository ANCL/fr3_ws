# HFS 力控整合进度

- 2026-11-27，保存上一轮未提交工作作为恢复点，并快进原开发分支至本地 `main` 的 `fd41a36`。
- 已迁入力控启动、参数、构建依赖、报告、图和分析脚本。两份硬件插件源码与基准一致，TCP 符号翻转只在 HFS 插件出口。
- 两个相关包均构建通过，正式入口支持原有 GUI 和录包参数。HFS 复测的生成 URDF 选择 `fr3_hmfc/HfsHardware`，离台近零、下压为正，0.578 s 因球头回弹触发 `contact_lost`，七轴力矩指令归零。复测数据位于 `results/gazebo-fr3-hfs-cartesian-force-hfs-hardware/`。
- 旧 exp020 使用 `Fic1Hardware`，运行 12 s 后通过原验收，最终估计接触力 4 N。详见 `results/exp020-hfs-force-integration-regression/regulation_validation.json`。
- 整合和回归验证完成，按用户指示提交并快进合并到本地 `main`。
