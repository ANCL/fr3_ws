# 进度

- 2026-11-28。从干净的本地 main 创建开发分支 `codex/hfs-run04-mu046`。既有两组 MCAP 及实机 Run 04 均可读。
- 在隔离 ROS 域中启动 `case:=run04 friction_mu:=0.46`，新录包与接触日志保存在 `results/hfs-hybrid-run04-friction/mu046/`。
- 首次运行在力参考开始约 0.700 s 后进入 `invalid_state`。关节遥测最大时间戳间隙为 46.0 ms，停止前采样状态有限。已保存到 `attempts/mu046-first/`，在另一隔离 ROS 域按同配置复测。
- 对照脚本保留原来两组的默认使用方式，增加 `--include-mu046` 生成四组对照，并输出各窗 Z 向力的有符号平均偏差。
- 第二次同配置也出现 `invalid_state` 和 81.8 ms 的关节消息时间戳间隙，正常接触日志仍以 1 ms 采样。保存到 `attempts/mu046-second/`。
- 第三次把控制器状态查询移到录包结束后，物理与控制配置沿用原值。已越过前两次的停止点。对照脚本的默认路径复算既有两组指标，与原 JSON 逐项一致。
- 第三次录包完整，力斜坡后 41.1 s 到达 `complete`，力矩指令归零。比较脚本核对三组模型、世界和控制器配置，物理与控制参数中只有摩擦系数不同。旧指标逐项保持相同。
- 0.46 相对 0.24 的全过程 X 位移 RMSE 下降 0.219 mm，X 速度 RMSE 增加 0.0489 mm/s。5–35 s 内速度误差基本相同。Z 向力 RMSE 全过程增加 0.0607 N，滑动段增加 0.0970 N。
- [中文报告](../../reports/zh-cn/gazebo-fr3-hfs-hybrid-run04-friction.md#摩擦系数-046-扩展工况)和英文版已更新，已核对四组曲线、12 个图表文件、76 个报告链接、Python 语法和 `git diff --check`。完整数值位于 `results/hfs-hybrid-run04-friction/comparison-with-mu046.json`。
- 提交前核对两轮运行的提交与工作区，控制器子模块均指向 `fac6089`，子模块工作区干净。用户已确认在此条件下提交本次改动。
