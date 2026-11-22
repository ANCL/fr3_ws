# FR3 固定球形工具头进度

- 当前状态：等待用户预览审核
- 当前阶段：工具描述与静态预览已验证；接触实验待审核后开展
- 最后更新：2026-11-21（America/Edmonton）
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

1. 用户审核球头外观、安装方向和尺寸；若需调整，先更新几何并重复检查。
2. 审核通过后按 PLAN 第四步建立独立球头 FIC1 工况；当前几何预览仍采用旧 q0，球心高度约 0.153 m。新接触实验应重新求初态，使球心位于平面高度加球半径再减预载压入量，统一 TCP/惯量/雅可比/支撑指令。
3. 验证完整轨迹的球面接触与腕部/杆间隙，随后补充结果曲线、双语说明并提交。合并与推送分别等待授权。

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
