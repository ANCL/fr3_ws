# 迁移进度

- 状态：已完成
- 日期：2026-11-29
- 分支：`codex/fork-migration`

- 主仓库及 7 个递归子模块起始工作区均干净。个人主仓库 `main` 和本地起点均为 `df0f97a`。
- 已补建 `zichen929/libfranka-common`，其 `master` 为锁定提交 `2e090a6`。
- 已将主仓库和所有子模块的 `origin` 指向个人仓库。子模块的原远端保留为 `upstream`。
- 已通过 `git ls-remote` 核对 7 个子模块分支的锁定提交。`franka_ros2/jazzy` 已快进到 `9b2f3c7`。两个 ros2_control fork 的 `jazzy` 分别指向 `b49f1ff` 和 `9001905`。`libfranka/fr3-workspace` 已发布 `39feffd`，该提交只改了嵌套子模块地址。
- 已用 GitHub CLI 的设备授权将主仓库远端 `main` 快进到 `88e0d42`。随后从 GitHub 在空目录运行 `git clone --branch main --recurse-submodules`，主仓库和 7 个递归子模块均检出成功。逐项核对了 fork 地址、锁定提交及工作区状态。
