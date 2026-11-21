# FIC1 FR3 Gazebo 移植进度

- 当前状态：已完成
- 当前阶段：验收、文档与开发分支提交
- 最后更新：2026-11-21

## 已完成及验证
- 根工作区 `git status --short` 为空，起始分支 main；已创建 `codex/fic1-fr3-gazebo`。
- 已阅读全局/项目 AGENTS.md、task-handoff、ponytail、simulation-docs 和原平台 README/接口/交接记录。
- 已阅读 TCST26-1104 的 FIC1/FIC2：同一真实几何下参考转换等价，本任务使用 Cartesian FIC1，kf=0。
- MATLAB FR3 只启用关节 2/4，其他轴理想锁定；无负载法兰点接触，初始 base [0.45,0,0.20] m，目标 [0.75,0,0.20] m，参考初点 [0.55,0,0.20] m，36 s，kp=25、kv=22、fd=10。

- MATLAB 独立重算通过：18,001 个 2 ms 网格样本；导出 181 个模型核对点。libfranka 的 J、M、G、C*dq、Jdot*dq 和力矩最大绝对差 4.62e-13。
- fr3_hmfc 首轮编译通过。官方 URDF 的 0.2 干摩擦导致约 7.66 mm 终点偏差，已在生成的任务模型中去除，与 MATLAB 理想关节一致。
- 诊断运行发现 controller_manager 将异步 /clock 时间传入 update，产生重复时间戳。新增薄硬件装饰器，仅转发标准接口并导出物理 read 时间；不修改上游。
- 首次同时启动两次运行时 DDS 域重复导致加载冲突；运行器已为每次实验选择独立域和 Gazebo 分区，诊断数据保留。

- 完整同步运行位置最大差 0.0574 mm、速度差 2.21 mm/s；力在低速阶段出现约 4 N 尖峰，验收未通过，证据保存在 diagnostics/synchronous_cached_link。
- 50 微秒诊断复测同样出现尖峰，零力矩步计数在激活后保持不变。低速时连杆 Pose/WorldLinearVelocity 组件连续数毫秒保持旧值，关节状态持续变化；已将接触点 p/v 改为物理 JointPosition/JointVelocity 的精确 FR3 平面运动学，真实外力仍作用于 Gazebo link4。
- ResourceManager::read 同样替换传入的 time，因此最终物理时间由 contact PreUpdate 写入自定义 ECM 组件，再经薄硬件接口导出；当前仿真时间日志每 1 ms 严格前进。
- 最终修复版本已编译，正在运行 results/fic1_fr3_20deg/gazebo；PID/会话由当前对话运行器管理，待 fic1_complete.txt 后执行比较。

- 最终完整实验通过：100 微秒物理步长，36 s、36,001 个严格 1 ms 样本；位置最大差 0.0574 mm、速度最大差 0.672 mm/s、50 ms 后逐物理步最大力差 0.0593 N。
- 最终半步长复测通过：50 微秒，位置最大差 0.0558 mm、速度最大差 0.491 mm/s、50 ms 后最大力差 0.0292 N。两次 Gazebo 最大位置差 2.11 微米。
- 主实验最小反力 9.13 N、最大穿透 11.6 微米、最终切向误差 0.00446 mm；关节最大速度 0.319 rad/s、加速度 7.82 rad/s²、力矩 43.1 N·m，位置/速度/力矩检查通过。
- 已生成 9 组单栏/双栏 PNG 与矢量 PDF、18 s 场景图和 361 帧 GIF；视觉检查修正了预览图边距，全部媒体解码通过。
- 双语结果文档、README 和构建包选择已同步；原 AGENTS.md、旧任务记录及上游源码保持原样，hmfc 工作区干净。
- fic1_collect_evidence.py：两次完整运行、181 个模型核对点、9 组图、361 帧动画、138 个本地链接和 62 项源文件/数据哈希通过。Python 语法、shell 语法、git diff --check 通过。
- fic1_process_audit.json：本任务运行器、launch 和 Gazebo 进程均已退出。诊断 CSV 无损压缩保留，启动日志以 txt 备份纳入版本管理。

## 问题与决策
- 官方 Franka Gazebo 装饰器按模拟关节顺序填充七维模型状态；直接删除五轴会导致状态索引错配。采用通用 gz_ros2_control 的两轴 effort 接口，控制器调用官方 libfranka 离线七轴模型并重建锁轴状态，显式包含重力。
- 接触采用施加于真实 Gazebo 连杆的单侧点平面弹簧阻尼力；与 MATLAB Spatial Contact 的刚度/阻尼对齐，作为刚性 ODE 的物理近似。
- 首次分支写入受 Git 元数据只读沙箱限制，已通过授权提升完成。

## 下一步
1. 等待用户确认是否将 codex/fic1-fr3-gazebo 合并到 main；当前任务保持未推送状态。
2. 当前工作覆盖理想锁轴与无负载仿真。七轴独立运动、负载、实机标定和控制周期硬实时验证属于后续任务。

## 恢复入口
- 结果说明：docs/zh-cn/fic1-fr3-20deg.md。
- 源包：src/fr3_hmfc；脚本：scripts/fic1_*。
- 重复验收：python3 scripts/fic1_collect_evidence.py。
- 新实验：source scripts/simulation_env.sh 后执行 python3 scripts/fic1_run.py --output results/fic1_repeat；输出目录必须为空。
