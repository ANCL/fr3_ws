# FR3 固定球形工具头进度

- 当前状态：已完成
- 当前阶段：完整球头 FIC1 仿真及双语结果归档
- 最后更新：2026-11-22（America/Edmonton）
- 工作区：`/home/zichen24/Workspace/fr3_ws`
- 分支：`codex/fr3-spherical-tool`

## 已完成及验证

- 启动检查：`git status --short` 为空，当前主分支基线为 `2115f46`；已建立独立任务分支。
- 已阅读全局与项目 AGENTS、task-handoff、ponytail、simulation-docs；检查既有七轴交接、双语 README、offline-hardware 文档、launch、控制器、模型计算、接触插件和硬件适配器。
- 已阅读 hmfc 的 FIC1 推导及 Simscape 文档组织。FIC1 使用已知几何、运动前馈与误差反馈，kf=0 时法向力前馈；现有七轴实现增加五个姿态坐标保持，后端单独提供重力。
- 现有七轴接触插件将法兰点作为接触/速度计算点，在 link7 上施加含偏移力矩的世界 +Z 反力；机器人碰撞几何被移除，平面为可视几何。下一阶段须将该机制统一迁移到球头几何。

## 问题与决策

- 使用项目自有 Xacro 包装官方机器人并附加固定工具，避免修改上游。
- 先实现静态预览；用户审核通过后再建立和运行球头控制仿真。
- 新工况采用球心 TCP：水平平面接触点为球心减去世界法向乘球半径，法向力作用线通过球心。后续需统一 TCP、载荷与参考高度。

## 下一步

1. 向用户汇报验收数据、运行入口与结果文档；用户确认后再合并到 main，推送另行授权。

## 预览阶段完成及证据

- 新增 `config/fr3_sphere.urdf.xacro`：复用官方模型，法兰 link8 固定安装连接杆和球头；保留可视/碰撞几何及实心体解析惯量；工具质量合计 0.150 kg。
- 初始候选球心偏置 60 mm 在旧 q0 下与官方 link7 碰撞网格存在 0.378 mm 的切平面干涉；已调整球心偏置为 80 mm、杆长为 70 mm、球半径 20 mm、总伸出 100 mm。修正后 link7 最小间隙 11.4 mm，link4–6 间隙均更大。完整轨迹间隙由下一阶段验证。
- 新增 `sphere_preview.launch.py`：单独生成可动 URDF 和冻结姿态 URDF；Gazebo 静态展示，提供初始相机、鼠标视角操作和固定 TF，保持窗口打开。
- `colcon build --symlink-install --packages-select fr3_hmfc` 成功；Python 编译、`check_urdf`、无界面与图形 Gazebo 插入均通过。ROS/Gazebo 本机通信运行采用沙箱外授权执行。
- 新增 `scripts/sphere_tool_check.py`，验证七活动关节、安装链、解析惯量、可视/碰撞一致性、全部连杆冻结姿态一致、link4–7 STL 顶点相对切平面的间隙、Gazebo SDF 球体/杆保留及 link7 合并质量增加 0.150 kg；检查通过。
- 最终检查数据：`results/sphere_preview_review/{sphere_robot.urdf,sphere_preview.urdf,sphere_preview.sdf,sphere_validation.json,*_converted.sdf,check_urdf.txt,scene.pbtxt}`。实际 Gazebo 场景响应包含球头、杆和半径 0.02 m；截图为 `docs/figures/sphere_tool/gazebo_preview.png`，已目视确认。
- 新增双语 `docs/sphere-tool.md` / `docs/zh-cn/sphere-tool.md`，同步两份 README，采用 simulation-docs 的运行→模型→接口→配置→验证→预览顺序。
- 验证用旧预览已停止；第一次 GUI 退出时 gz Ruby 包装报告进程已不存在，但其子进程退出完成。最终审核 GUI 继续运行，分区 `fr3_sphere_preview_gui_review`、ROS domain 86；启动终端会话由本次工具维护。
- 本轮仅完成预览审核节点；完整控制仿真尚待用户审核，按用户要求独立评估新工况。
- 最终文档检查：6 份文档的 115 个本地链接和代码围栏通过，Python 编译及 `git diff --check` 通过。预览阶段提交标题为 `Add fixed spherical FR3 tool and Gazebo review preview`，提交保存在本任务开发分支。

## 用户预览命令

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
export ROS_DOMAIN_ID=86 GZ_PARTITION=fr3_sphere_preview
ros2 launch fr3_hmfc sphere_preview.launch.py gui:=true output_dir:="$PWD/results/sphere_preview_manual"
```

按 Ctrl+C 退出；同一分区中的旧预览先停止。当前工具窗口已可供审核。

## 接触阶段：实现与首轮验证

- 用户审核通过后，沿用本任务分支继续；新增独立 `fic1_sphere.launch.py`，复用七轴控制器、接触和硬件适配器。
- 启动从已审核 URDF 提取球半径、偏置、总质量、质心和惯量，写入运行配置；通过 RobotState 提供球心 TCP 和载荷。官方 Gazebo 后端从完整 URDF 补偿一次带载重力。载荷外力估计采用带载残差和原5 Hz滤波。
- 逆解初态 q2=0.286 rad、q4=−2.02 rad，其余姿态坐标保持原值；球心 x=0.450 m、z=0.220 m 减9.98 μm预载压入量。控制器法向参考为球心高度0.220 m，接触模型使用球面最低点。
- 编译、Python检查、原默认夹具与球头夹具通过。181点原平面退化误差2.13e−14；50点带载URDF与RobotState模型最大差8.88e−16；球心Jdot方向导数最大差4.57e−13；同一实际插件通过预载接管、渐变、接口顺序、再激活及时间/快照/关节限值故障检查。
- `results/fic1_spherical_tool/gazebo` 为100 μs诊断完整运行：36 s /36,001样本；力9.48–10.1 N，最小杆间隙22.1 mm、法兰间隙79.6 mm、连续腕部间隙保守下界36.4 mm、限幅0、指令状态差0。
- 该诊断的瞬时最小力略低于冻结阈值9.5 N，因此保留报告中的失败状态，主实验改用50 μs、半步长25 μs，其余配置保持原值。新主实验写入 `final`，半步长写入 `half_step`，原诊断目录保持原样。

## 接触阶段：完整验收与结果

- 主实验 `final`（50 μs）与 `half_step`（25 μs）各完成36 s、36,001个同步控制样本，均通过冻结验收；两个步长最大球心位置差0.874 μm。完整数据、生成模型、控制配置和日志分别保存在上述结果目录。
- 主实验物理步力9.73–10.1 N；半步长9.85–10.0 N。球面最大压入均约10.0 μm，离面为零，最终切向误差3.10 μm。
- 最小法兰间隙79.6 mm、物理步杆间隙22.1 mm。官方link4–7碰撞网格每1 ms核验一次，采用所有物理步的关节速度极值及保守可达半径覆盖采样间运动后，末端网格间隙下界36.4 mm；接触点全程位于可视有限平面范围内。
- 七轴位置、速度、指令/总力矩及指令变化率通过；限幅0，模型状态误差0，上一指令状态误差0。最小映射奇异值0.116，主实验最大姿态偏差7.58e−5 rad；控制器计算时间中位数157 μs、最大676 μs。
- `scripts/fic1_sphere_verify.py` 生成两个 `fic1_validation.json`、`step_comparison.json`、`sphere_provenance.json`。诊断100 μs的失败报告保持原阈值与数据。球头任务按用户要求独立评价，采用物理步长收敛检查。
- 已更新双语 `sphere-tool.md` 和 README，包含一键运行且保持Gazebo窗口打开的命令、模型/接口/物理机制、验证表、全部九组LaTeX曲线及矢量PDF、实际Gazebo截图与七轴实测回放。
- 实际球头平面接触截图来自主/半步长运行；第一轮动画渲染中断，重绘采用与既有脚本相同的MathText处理动态LaTeX时间标签，完整121帧解码通过。最后调整力图高度以容纳标题与时间轴标签，已目视核对最终力图、位置图、力矩图、间隙图和场景。
- `process_audit.json` 通过：三个实验分区及已审核静态预览分区均无运行进程。静态预览根进程退出后残留的本任务Gazebo服务已按所属分区核验并结束。
- 文档6份、191个本地链接与代码围栏检查通过；Python编译、物理URDF解析、默认50 μs启动参数检查及git diff --check通过。九组PNG/PDF、GIF全部121帧及运动学一致性复核通过；源码、数据和实际共享库哈希已归档。
- 接触阶段提交标题为 `Validate seven-axis FIC1 sphere-plane contact with tool load`，保存在 `codex/fr3-spherical-tool`。本阶段不涉及上游子模块修改；合并和推送等待用户授权。
