# 实机子模块与编译检查进度

- 当前状态：验证完成
- 最后更新：2026-11-25

## 已完成

- 初始仿真工作区干净，`main` 位于 `8dc5ff6`。已创建 `codex/contact-control-franka-submodule`。
- GitHub 元数据确认实机 fork 为公开仓库，采用 HTTPS URL。原实机仓库当前提交与本地 `origin/main` 同为 `c8ab858`。
- 已从公开远端克隆并登记为 `src/contact-control-franka` 子模块，Git 链接固定到 `c8ab858`。
- 已添加 `scripts/check_contact_control_franka_build.sh`，从仿真安装前缀选择 libfranka 0.18.2，单独构建实机 CMake 目标。已同步更新中英文 README。
- 默认 `scripts/build.sh` 构建完成 19 个包，日志中未出现 `contact_control_franka`。独立检查构建了全部 13 个实机可执行文件，逐一用 `ldd` 确认链接到工作区安装的 `libfranka.so.0.18.2`。日志位于 `evidence/contact-control-franka-simulation-build.txt` 与 `evidence/contact-control-franka-compile-check.txt`。
- 在临时目录验证了实机子模块缺失、libfranka 安装缺失和 libfranka 版本为 0.20.5 三种情况，脚本均在 CMake 配置前报错退出。验证范围为本地编译和链接。

## 版本控制

- 用户已确认提交改动、合并到本地 `main` 并删除开发分支。
