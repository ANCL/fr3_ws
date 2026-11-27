# HFS 硬件插件拆分进度

- 2026-11-27，原工作树保留上一轮力控仿真的未提交改动。本任务使用从本地 `main` 创建的 `codex/hfs-hardware` 独立工作树。
- 已注册独立的 `fr3_hmfc/HfsHardware` 和共享库。HFS 解析场景通过场景定义选择该插件；旧 FIC1 和 exp020 解析场景走原插件。HFS 副本使用上一轮通过测试的 `fr3_tcp` 力符号。
- 已更新 HFS 场景中英文说明和 README 索引。正在构建并验证两条运行路径。
- 若与上一轮尚未提交的 HFS 力控改动整合，需把那一轮加在共享 `Fic1Hardware` 上的 TCP 符号翻转留在新插件，避免改变旧插件。
- 独立工作树中完成 `fr3_hmfc` 构建，ament 插件索引包含两份 XML 注册。核对生成的 HFS 原生模型仍选择 `GazeboSimSystem` 且保留球头碰撞体。
- HFS 解析模型选择 `HfsHardware`，实测去皮反馈近零、调力阶段为正力。球头回弹后在 0.577 s 触发 `contact_lost`，七轴力矩指令最终归零。见 `results/hfs-hardware-cartesian-force/validation.json`。
- 旧 exp020 调节工况使用 `Fic1Hardware`，完成 12 s 仿真并通过原报告脚本的验收。末端估计接触力 4 N，最后 2 s 估计误差上限 4.1e-08 N。见 `results/exp020-fic1-hardware-regression/regulation_validation.json`。
- 实现和回归验证已完成。用户已确认提交、快进合并到本地 main 并删除开发分支。
