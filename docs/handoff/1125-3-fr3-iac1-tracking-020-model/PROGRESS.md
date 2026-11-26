# 020 工况 Gazebo 建模进度

- 2026-11-25，America/Edmonton。
- 专属分支为 `codex/fr3-iac1-tracking-020-model`，从审稿提交 db5fb06 建立独立工作树。
- 已完成 Gazebo 可动模型与静止启动验收。下阶段为 020 接触寻面与 IAC1 tracking 控制器。

## 完成与验证

- 官方 FR3 保留七个转动关节和标准 Gazebo effort 接口。装夹工具和台面以用户给定尺寸建模，原始首帧和来源哈希随配置保存。
- `fr3_hmfc` 独立构建成功。URDF 检查、Gazebo SDF 转换和模型核查通过。初始球底间隙为 2.14 mm，杆部间隙为 9.19 mm。
- 有界面和无界面均验证连续 2 s 仿真时长、七轴状态和两个 TF。有界面核查确认七个 effort 接口可用并保存了 Gazebo 截图。结果目录为 `results/iac1_tracking_020/{gui,headless}/`。
- [中文启动与模型说明](../../reports/zh-cn/iac1-tracking-exp020-model.md) · [英文说明](../../reports/iac1-tracking-exp020-model.md)
