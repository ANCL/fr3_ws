# HFS 官方夹爪场景进度

- 2026-11-27，从干净的 `main` 创建 `codex/gazebo-fr3-hfs-franka-hand`。
- 已将 HFS 切换到官方夹爪，两侧手指各固定在外移 12 mm 的位置。安装面距法兰 66 mm，球头直径 25 mm，工具总长 125 mm，台面升至 217 mm。
- `fr3_hmfc` 编译和安装通过。原生 GUI 启动并发布七轴状态。URDF 与 SDF 检查确认球底初始间隙 2.05 mm，轴与两侧手指各有 3.98 mm 横向间隙。
- 解析接触后端通过启动检查，起始姿态记录零法向力，固定总成的空间惯量与 Pinocchio 从完整 URDF 得出的值一致。原 exp020 预览通过几何和启动检查。
- 验收产物位于 `results/gazebo-fr3-hfs-franka-hand-review/`。验收窗口通过用户服务 `fr3-hfs-hand-preview.service` 启动。
- 用户确认提交场景改动、合并到本地 `main` 并删除开发分支。
