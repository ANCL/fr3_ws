# 进度

- 进行中，2026-11-27。工作区和控制器子模块均已建立 `codex/hfs-force-vertical` 分支。
- 已核对现有 HFS 解析接触入口、控制器和录包分析脚本。Run 12 初始工具倾角为 2.78°。对准姿态将改变球心高度，需同步校准台面。
- 下一步接入腕部参考、构建两个 ROS 包并运行配对试验。
- 已注册 `CartesianForceVerticalController`，由 HFS 启动参数 `wrist:=vertical` 启用。配对基准使用 `wrist:=aligned-hold`，与垂直版共用与表面法向对准的初态和 0.100 mm 间隙。
- `fr3_contact_controller` 和 `fr3_hmfc` 已构建。默认沙箱禁止 ROS 和 Gazebo 的本机套接字，已用获准的本机网络运行录包。
- 2 N 两轮进入 `complete`，平台力反馈误差均方根约 0.0083 N。10 N 配对仿真已启动。对比数据保存于 `results/hfs-force-vertical/`。
- 已完成四轮无界面仿真及后处理。2 N 与 10 N 的原版对准保持、垂直跟踪均进入 `complete`，终止力矩归零。实际初始间隙为 0.100 mm，生成模型的初态和台高在每组内一致。
- 2 N 最大倾角由原版 0.0428° 增为 0.0678°。10 N 峰值由 0.382° 降至 0.342°，倾角均方根由 0.295° 升至 0.333°。两组反馈力平台误差相近。独立正运动学复核了生成模型和倾角提取。
- 双语报告位于 `docs/reports/gazebo-fr3-hfs-vertical.md` 及 `docs/reports/zh-cn/gazebo-fr3-hfs-vertical.md`。两份 README 已更新。录包、CSV、指标和曲线均在 `results/hfs-force-vertical/`。
- 状态已完成，工作区及 ROS 子模块改动待确认提交。
