# HFS Run 12 力控对照进度

- 子模块 `main` 已通过 `git pull --ff-only` 从 `ff2153e` 更新至 `24c5091`。工作区分支为 `codex/hfs-force-run12`。
- 上游 ROS 包和插件已改名。同步本项目的入口、依赖和报告脚本，以便加载新插件并继续处理历史录包。
- 已构建 `fr3_contact_controller` 和 `fr3_hmfc`。默认 2 N 入口运行至 `complete`，关节力矩入口成功激活改名后的 `JointController`。
- `case:=run12` 取实机激活前六帧中位姿态，校准台高后录得约 0.100 mm 间隙。核对两轮均为 5 kHz、50 µs 物理步长，除此工况的姿态、台高和力参考外，原接触及控制器配置一致。
- 首轮及复测分别在 `results/gazebo-fr3-hfs-cartesian-force-run12/` 和 `results/gazebo-fr3-hfs-cartesian-force-run12-repeat/`。两轮首次碰撞反力峰值约 16.1 N，回弹顶点仍有约 1.14 µm 压入。两轮在 10 N 平台约 3.83 s 触发 20 mm 工作空间保护。
- 已完成双语报告和曲线。进入力控后 1.90–3.90 s 内，实机与仿真力估计的均方根误差分别为 0.595 N 和 0.0818 N。改动待确认提交。
- 已将 Run 12 起始角设为 HFS 默认初态，台面扩大到 0.60 m × 0.55 m，模型与录包均验证初始间隙约为 0.100 mm。子模块分支 `codex/hfs-workspace-limit` 将原 20 mm 行程上限参数化，HFS 配置设为 60 mm。
- 60 mm Run 12 录包在 `results/gazebo-fr3-hfs-cartesian-force-run12-workspace-60mm/`，运行时参数读取为 0.06 m。10 N 保持 4.85 s 后，第 4 轴触发 0.100 rad 行程保护。默认 2 N 在 `results/gazebo-fr3-hfs-cartesian-force-default-run12-pose/` 验证连续保持 2 s 并完成卸载。双语报告已新增本轮结果。
- 已撤销 60 mm 覆盖和控制器参数化补丁，子模块源码与 `24c5091` 一致。重新构建后，10 N Run 12 在 X 向位移约 20.0 mm、保持 3.83 s 时触发 `workspace_limit`。保留实机默认姿态及 0.60 m × 0.55 m 台面，录包初始间隙约 0.100 mm。结果在 `results/gazebo-fr3-hfs-cartesian-force-run12-restored-20mm/`。
