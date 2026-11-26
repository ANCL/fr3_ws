# 零切向位移 IAC1E2 实验进度

- 2026-11-25。分支 `codex/fr3-iac1e2-zero-displacement` 起自 020 模型提交 88760ff。
- 完成零位移力调节控制器、垂直接触初态、两个物理步长运行及双语报告。
- 50/25 μs 各记录 12 s，从 0.5 s 起持续跟踪 4 N。主运行切向漂移峰值 0.571 μm、法向位移 3.33 μm。两档持续接触且无力矩限幅。
- 标准 `fic1_seven_check` 回归与 020 原始预览的生成模型检查通过。
- [中文运行及结果](../../reports/zh-cn/iac1e2-exp020-regulation.md) · [英文报告](../../reports/iac1e2-exp020-regulation.md)。原始 CSV 和验收结果保存于 `results/iac1_tracking_020/regulation_{50,25}us/`。
- GUI 实跑确认记录结束后窗口保持打开，物理仿真持续推进。
