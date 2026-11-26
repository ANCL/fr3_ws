# 020 Gazebo 模板进度

- 2026-11-25。开发分支为 `codex/fr3-020-gazebo-template`。
- 共用的模型装配与 Gazebo 启动逻辑已提取。模板提供外部初态 JSON、控制器 YAML、激活名单和接触后端入口。
- 已通过 `fr3_hmfc` 构建、原预览与摩擦工况生成文件逐项对照，以及 Gazebo 运行核查。模板的原生碰撞模式通过七轴状态与 TF 核查。解析接触模式由独立 launch 包含，加载自定义初态和控制器并完成 12 s。原摩擦入口也完成 12 s。
- [中文模板说明](../../reports/zh-cn/iac1-tracking-exp020-model.md) · [英文说明](../../reports/iac1-tracking-exp020-model.md)。验证证据在 `results/iac1_tracking_020/template_validation/`。
- 工作已完成，用户已确认提交、合并到 main 并删除开发分支。
