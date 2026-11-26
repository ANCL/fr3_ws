# 进度

- 当前状态：已完成
- 最后更新：2026-11-26
- 分支：`codex/ac2e2-iac2e2-gazebo`
- 工作树：`/tmp/fr3-ac2e2-iac2e2-gazebo`，由 `fd5ea7f` 创建
- 持久结果：`/home/zichen24/Workspace/fr3_ws/results/ac2e2_iac2e2`，工作树内保留同名相对链接

## 完成与验证

- 核对 hmfc 原稿、两份贡献比较计划及已有 A1E2 配对。理想模型的正确有效角不变性适用于 IAC2E2，AC2E2 的角速度由运动残差驱动。
- 新增 FIC2、AC2E2、IAC2E2 独立球头入口，共用标量参考、姿态与直接力反馈。IAC2E2 在七轴模型中使用动量行 `T_c^T Lambda J_xz`、实际限幅力矩和保持前一关节速度的模型行变化。
- 独立工作树复用原工作区的 ROS 2 Jazzy / Gazebo Harmonic / libfranka 0.18.2 安装依赖。编译 `fr3_hmfc` 成功，既有 `fic1_contact_check` 的模型、雅可比、IAC1 动量及控制器生命周期验证通过。单独 C++ 断言验证了速度扰动参考的位置连续与切换前非零速度。
- 10 个 FIC2 构型扫描、20 个固定角探针、92 个配对矩阵条目均通过严格检查。校验包含时间覆盖、初始关节位置、有效初角、参考转换、力命令、AC2E2 更新和投影。有效数据最小启动反力为 9.73 N，启用后最小反力为 9.65 N。
- 切向零点处，正初角误差由 0.25° 收敛至 IAC2E2 的 0.000612°，AC2E2 终值为 0.254°。标称构型的正确初角工况中，50 µs 下 AC2E2 与 IAC2E2 峰值角漂移为 0.453° 和 7.82e-5°。AC2E2 相对 FIC2 的反力差在标称构型为 0.0274 N，在力灵敏度零点为 0.000267 N。
- 92 张逐工况矢量图、四组双语文档预览及 PDF 已生成。中英独立指南、配对报告和 README 链接通过检查。Gazebo 工况用无界面模式运行，GUI 启动参数已检查。

## 异常与复算

- ROS 2 与 Gazebo 的本机进程通信使用已批准的网络运行方式。一处快照启动超时和一处接触 CSV 尾部不足均复算；runner 在接触日志覆盖末条控制记录后退出。
- 三次启动偏离初始关节设定并在启用控制后 3.1–4.2 ms 出现零反力。保留完整试跑及 `ac2e2_startup_variants.json`，按 0.1 mrad 同初态容差复算并核验。
- 长批次达到工具运行时限后，从已完成工况处续跑。最终全部批次退出成功。

## 复现与收尾

- 在任务工作树根目录执行 `source scripts/simulation_env.sh`，按配对报告顺序运行 `scripts/ac2e2_gazebo_matrix.py`、`scripts/ac2e2_gazebo_report.py` 和 `scripts/ac2e2_gazebo_plot.py --all-plots`。
- 完成 `git diff --check`、Python 语法核对与结果链接检查。提交等待用户确认。
