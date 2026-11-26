# 仿真与实机适配进度

- 当前状态：离线与仿真阶段完成，实机阶段待授权
- 更新日期：2026-11-26
- 实施分支：`codex/contact-controller-sim-real-plan`

## 已核对

- 仿真 `main` 为 `fd5ea7f`，实机子模块固定 `c8ab858`，双方对齐目标为 libfranka `0.18.2`。
- 当前 exp020 静止调节采用七轴模型，实机 IAC1E2 跟踪采用关节 2、4 降阶模型。实机入口对 FCI 的基座系外力取反后去零，仿真后端已按环境反力方向发布同名信号。
- 核对了 exp020 场景和调节报告、实机跟踪代码、ROS 2 和 FCI 接口，以及历史 `020.csv` 和 `.conf` 的哈希。两个附件的哈希与前次对齐记录一致。
- 已按用户澄清明确 `contact-control-franka` 是双后端适配主体。共享核心、FCI 入口和 ros2_control 适配器源码都归该仓库。`fr3_ws` 提供仿真场景、插件注册与构建接入。
- 本阶段交付 [适配计划](PLAN.md)。验证范围为源码和现有记录核查。

## 实施约束与当前工作

用户授权实施至仿真验证，暂不连接实体 FR3。子模块工作分支为 `codex/iac1e2-sim-real`。已冻结 `c8ab858` 的原实现和离线重放模型，保存在 `evidence/contact-controller-sim-real/`。

- 已把既有控制周期提取到子模块的 `control/`，实机回调和 exp020 插件均使用该目标。两条构建入口通过。离线回放核对 495 个样本和 5 个退出结果，导出数值完全一致，另检查了重复周期。
- 使用原 020 附件配置，Gazebo 两次触发关节 7 行程保护。仅降低关节 7 保持阻尼后两个工况均完成，寻面转换期仍有约 29.8 N 峰值和短暂分离。最终采用独立 exp020 配置调整保持微分增益与寻面爬升，接触确认窗口为 50 ms，保留原限幅和验收。跟踪场景采用暂定的 30 kN/m 刚度和 800 N·s/m 阻尼。
- 最终 50 µs 和 25 µs 下的零位移和正 X 向 10 mm 工况全部通过。峰值反力为 6.10 N，末 2 s 最大反力误差为 0.0989 N，最大 X–Z 跟踪误差为 0.174 mm。寻面超时按预期退出，原 exp020 七轴静止调节回归通过。
- 原实机 `cartesian_iac1_tracking_control.conf` 保持原样，新增配置供 exp020 仿真使用。本次验证使用本地离线模型和 Gazebo。 [中文报告](../../reports/zh-cn/iac1e2-exp020-tracking.md) · [英文报告](../../reports/iac1e2-exp020-tracking.md) · [验证汇总](../../../results/contact_controller_sim_real/summary.json) · [构建产物哈希](../../../evidence/contact-controller-sim-real/final-artifacts.sha256)

## 后续起点

- `contact-control-franka` 的共享控制改动已提交为 `4773383`，并快进合并到本地 `main`。`fr3_ws` 的子模块指针随本次集成提交更新到该提交。
- 用户授权将工作区改动合并到本地 `main`，并在核对两个提交后清理开发分支。实体 FR3 的现场测量和验证以后按计划第三阶段开展。
