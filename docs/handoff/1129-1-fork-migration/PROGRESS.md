# 迁移进度

- 状态：进行中
- 日期：2026-11-29
- 分支：`codex/fork-migration`

- 主仓库及 7 个递归子模块起始工作区均干净。个人主仓库 `main` 和本地起点均为 `df0f97a`。
- 已补建 `zichen929/libfranka-common`，其 `master` 为锁定提交 `2e090a6`。
- 已在主仓库和 `libfranka` 的迁移分支更新子模块地址。远端的控制器、描述和嵌套 common 已有对应锁定提交。
- `franka_ros2` 的个人 fork `jazzy` 可从 `8c94664` 快进到 `9b2f3c7`。两个 ros2_control fork 需创建 `jazzy`。`libfranka` 的迁移提交将在 `fr3-workspace` 分支发布。
- 专用 SSH agent socket 已连通。等待其中加载 GitHub 密钥后继续推送。
