# FIC1：七轴 Gazebo 与 FR3 离线实机适配

[English](../fic1-offline-hardware.md) | [简体中文](fic1-offline-hardware.md)

本实验将 [FIC1](../../../hmfc/docs/zh-cn/TCST26-1104.md)扩展到七个活动 FR3 关节。Gazebo 与生成的真实后端配置使用同一个 `fr3_hmfc/Fic1SevenController` 插件和官方 Franka 模型/状态 ABI。任务坐标采用基坐标系 $X/Z$，$n=[0,1]^T$，环境施加于法兰的反力沿基系 $+Z$ 为正。原[理想锁轴实验](fic1-fr3-20deg.md)继续保留。

## 快速开始

使用[构建脚本](../../scripts/build.sh)准备工作空间后，一键打开 Gazebo，轨迹结束后保持窗口打开：

```bash
cd /home/zichen24/Workspace/fr3_ws
source scripts/simulation_env.sh
ros2 launch fr3_hmfc fic1_seven.launch.py gui:=true output_dir:="$PWD/results/fic1_preload_gui_manual"
```

按 `Ctrl+C` 停止；启动前先停止已有的直接 launch，每次选择新输出目录。需要无界面记录并自动退出时，在工作空间根目录运行：

```bash
source scripts/simulation_env.sh
python3 scripts/fic1_run.py --seven-axis --output results/fic1_preload_repeat
python3 scripts/fic1_seven_compare.py --run results/fic1_preload_repeat
```

追加 `--gui` 可显示 Gazebo 图形界面。运行器激活七轴 effort 接口，记录完整 36 s 仿真并停止子进程。每次运行选择新输出目录。末端从基系 $x=0.450$ m 向 $0.750$ m 运动，最终目标反力为 10 N。

## 运行方式与离线实机配置

验证环境为 ROS 2 Jazzy、Gazebo Harmonic、franka_ros2 3.6.1、franka_description 2.9.0、libfranka 0.20.5 和 ros2_control 4.50.0。精确版本保存在 [offline_contract.json](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_preload_startup/offline_contract.json)。

```bash
# 相同控制器和参考的半步长复测。
python3 scripts/fic1_run.py --seven-axis --physics-step 0.00005 --output results/fic1_preload_half_repeat
# 无接触检查：二维运动及五个姿态坐标保持，法向力目标为零。
python3 scripts/fic1_run.py --seven-axis --no-contact --output results/fic1_preload_free_repeat
# 离线生成真实后端文件，执行期间不启动硬件节点。
ros2 launch fr3_hmfc fic1_seven.launch.py backend:=hardware output_dir:="$PWD/results/fic1_hardware_config"
```

[启动入口](../../src/fr3_hmfc/launch/fic1_seven.launch.py)默认为 `backend:=gazebo`、`connect:=false`。硬件模式生成 `fic1_robot.urdf`、`fic1_model.urdf`、`fic1_controllers.yaml`。后续设备实验填写 `robot_ip` 并显式选择 `connect:=true`，控制管理器将加载官方 `franka_hardware/FrankaHardwareInterface` 描述和同一个控制器类型。提前停止使用 `Ctrl+C`；完成标志为 `fic1_complete.txt`。每次实验记录独立 ROS domain 和 Gazebo 分区。

物理步长、控制周期与日志间隔分别设置：物理步长为 100 μs 或 50 μs；控制器以 `fr3/robot_time` 的 1 ms 周期运行；控制器 CSV 保存每次更新，接触 CSV 每 1 ms 保存一次并包含区间内每个物理步的力极值。控制器通过 executor 定时器在 `update()` 之外写盘。七轴运行的墙钟超时为 600 s。

## 机器人与环境

| 项目 | 实现 |
| --- | --- |
| 机器人 | 单台官方 FR3，七个转动关节，无负载法兰、无夹爪 |
| 动力学 | 官方刚体、质心和惯量，由 Gazebo/DART 独立积分 |
| 仿真假设 | 理想关节；仅生成的仿真 URDF 移除关节摩擦和碰撞几何 |
| 任务 | 法兰基系 $X/Z$ 位置，接触平面为 $z=0.200$ m |
| 姿态保持坐标 | $q_1,q_3,q_5,q_6,q_7$，采用激活时的实测值初始化 |
| 名义保持姿态 | 上述五个坐标为 $(0,0,0,\pi/2,0)$ |
| 初始位置 | $[0.450,0,0.200]^T$ m；初始法向压缩 9.98 μm |
| 参考 | $p_{d,x}:0.550\to0.750$ m，沿用原 36 s 五次轨迹 |
| 重力 | 基系/世界系 $[0,0,-9.81]^T$ m/s²，由后端补偿一次 |
| 力矩限制 | 关节 1–4 为 87 N·m，关节 5–7 为 12 N·m |
| 工具与负载 | 仿真采用单位工具/刚度变换与零负载；硬件采用实测 RobotState 字段 |

真实 URDF 保留官方几何和关节物理属性。工具与负载由 `F_T_EE`、`EE_T_K`、`I_total`、`m_total`、`F_x_Ctotal` 提供，全部模型计算使用同一份状态快照。后续实机实验先将 `initial_preload` 设置为实测接触预载，并标定实际 TCP、负载和表面，使基坐标任务符合本实验的平面与参考设置。任务几何在 [seven_control](../../src/fr3_hmfc/include/fr3_hmfc/fic1_seven.hpp)中定义，姿态参考取自激活状态。

## 接触机制

[七轴接触系统](../../src/fr3_hmfc/src/fic1_seven_contact.cpp)读取七轴物理位置和速度，计算官方法兰运动学，并施加

$$
\delta=0.200-p_z,\qquad
f=\begin{cases}\max(0,10^6\delta-10^3\dot p_z),&\delta>0,\\0,&\delta\leq0.\end{cases}
$$

力施加于 link 7 的法兰点，力矩平移为 $(p_{\rm flange}-p_{\rm link7})\times[0,0,f]^T$。使用物理关节状态计算运动学，保留低速状态的求解器精度。关闭接触时，该插件仍持续提供物理时间。

首 1 s 采用五次平滑系数 $a(t)=s^3(10-15s+6s^2)$，$s=\operatorname{clip}(t,0,1)$，逐渐建立运动指令，同时将法向力从已知预载 $f_0=9.98$ N 过渡到 $f_d=10$ N：

$$f_c(t)=(1-a(t))f_0+a(t)f_d.$$

在 effort 接管前，仿真后端将等效预载支撑指令 $c-J_z^Tf_0$ 写入 `tau_J_d`；接管后记录实际上一周期的 effort 指令。控制器保留上一指令与初始模型指令的差值 $r_0$，并以 $(1-a)$ 衰减，使首条指令连续，在启用运动控制的同时保持法向支撑。全程正接触检查采用每个物理记录区间的最小、最大力，并保留原 $t\geq2$ s 的力对照窗口。

## 接口与控制

控制路径为 `FIC1 → ros2_control → 硬件后端 → Gazebo / FR3`。[仿真适配层](../../src/fr3_hmfc/src/fic1_seven_hardware.cpp)包装官方 Franka Gazebo 后端，增加同步 `fr3/robot_time`，并将其估计外力统一为“环境施加于机器人”的正负号。原基础平台沿用原始反作用约定。接触施加力真值与估计外力分别记录。

| 接口 | 方向与含义 |
| --- | --- |
| `fr3_joint1/effort` … `fr3_joint7/effort` | 控制器 → 后端，去重力力矩 |
| 各轴 `position`、`velocity`、`effort` | 后端 → 控制器，完整七轴状态 |
| `fr3/robot_model`、`fr3/robot_state` | 官方模型指针和 RobotState 线程安全状态盒 ABI |
| `fr3/robot_time` | 物理/机器人时间，秒 |
| `fr3_tcp/force.*`、`torque.*` | 两套配置均声明六个标量状态，采用刚度坐标系 K |
| `/joint_states`、`/tf`、`/tf_static`、`/clock` | 标准发布器与 Gazebo 时钟桥接 |

[语义快照适配器](../../src/fr3_hmfc/include/fr3_hmfc/franka_snapshot.hpp)绑定官方 ABI，每次更新显式读取一次状态。固定版本的 `FrankaRobotModel` 以墙钟时间缓存状态，其刷新函数为私有方法；项目内的小型适配器使本周期全部动力学计算使用同一份快照。控制器逐周期核对模型与关节状态一致性以及时间戳时效。

定义 $y=(p_x,p_z,q_1,q_3,q_5,q_6,q_7)^T$、$A=\partial y/\partial q$、$b=\dot A\dot q$。前两个加速度坐标为 $a(t)u_p$，其中原 FIC1 为 $u_p=\ddot p_d+22(\dot p_d-\dot p)+25(p_d-p)$；后五个为 $100(q_h(0)-q_h)-20\dot q_h$。当 $k_f=0$ 时，

$$
\tau_c=c+MA^{-1}(u-b)-J_z^T f_c(t)+(1-a(t))r_0,\qquad
\tau_{\rm plant}=\tau_c+g,\qquad f_d=10.
$$

完整质量矩阵保留与五个保持坐标的耦合。在支撑匹配（$r_0=0$）的刚性正接触下，外力项为 $J_z^T(f-f_c)$，$f=f_c$ 恢复目标运动与姿态方程。保持误差为零时，关节 2/4 子方程恢复原平面 FIC1。几何解析 $\dot J\dot q$ 使用全部七轴速度与模型关节原点。

激活时读取实测状态、已标定的 `initial_normal_force` 和此前的 `tau_J_d`。静止时的初始模型指令为 $c_0-J_{z,0}^Tf_0$，保留残差为 $r_0=\tau_{\rm prev}-\tau_{\rm model}(0)$。指令遵循各轴力矩限制及 1000 N·m/s 的变化率限制，同时保存原始计算值和实际发送值。非有限状态、无效或重复时间、陈旧模型状态、接近奇异的映射、关节越限，以及启动后超过 2 mm 的离面间隙，均返回控制器 `ERROR` 并将力矩命令释放为零；后端继续承担重力补偿。正常停用同样释放命令。

## 参数、构建与配置生效

| 来源 | 功能与生效方式 |
| --- | --- |
| [fic1_parameters.json](../../src/fr3_hmfc/config/fic1_parameters.json) | 原参考、初态、控制频率与标定的初始预载；修改后重启 |
| [fic1_seven.hpp](../../src/fr3_hmfc/include/fr3_hmfc/fic1_seven.hpp) | 完整控制律、任务几何、保持增益与奇异性阈值；修改后编译 |
| [fic1_seven_controller.cpp](../../src/fr3_hmfc/src/fic1_seven_controller.cpp) | 生命周期、限值与缓冲日志；修改后编译 |
| [fr3_hardware.urdf.xacro](../../src/fr3_hmfc/config/fr3_hardware.urdf.xacro) | 组合官方机器人和硬件宏；重新生成 URDF |
| [fic1_seven.launch.py](../../src/fr3_hmfc/launch/fic1_seven.launch.py) | 后端选择、世界、硬件和控制器配置；重新启动 |
| [fic1_seven_compare.py](../../scripts/fic1_seven_compare.py) | 直接与 hmfc 已有 ODE 比较，执行冻结阈值检查 |
| [fic1_seven_plot.py](../../scripts/fic1_seven_plot.py) | LaTeX 图表与实测关节运动回放 |
| [fic1_seven_audit.py](../../scripts/fic1_seven_audit.py) | 离线检查真实/仿真配置和库依赖 |

```bash
source scripts/simulation_env.sh
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install --packages-select fr3_hmfc --cmake-args -DCMAKE_BUILD_TYPE=Release
ros2 run fr3_hmfc fic1_seven_check results/fic1_fr3_20deg/reference/fic1_model.urdf results/fic1_fr3_20deg/reference/fic1_model_checks.csv
python3 scripts/fic1_seven_audit.py --run results/fic1_fr3_preload_startup/final
python3 scripts/fic1_seven_plot.py --run results/fic1_fr3_preload_startup/final
```

## 验证内容与结果

对照直接读取 [hmfc FR3 −20° FIC1 已有 ODE CSV](../../../hmfc/results/fic1_nac1_iac1_fr3_20deg/fic1/wam_move_kf_0.csv)，映射为 $p_x=0.450+x_t$、$p_z=0.200$、$\dot p_x=\dot x_t$ 和 $(\tau_2,\tau_4)=(-\tau_1^{\rm ODE},\tau_2^{\rm ODE})$。本次未重新生成 ODE。原 ODE 直接启用完整运动反馈，七轴实验将运动控制平滑启用 1 s，同时保持已有接触预载；分别报告全程差异与预设的 $t\geq8$ s 跟踪比较窗口。两者沿用相同的 FIC1 增益、物理参数与 36 s 参考，七轴模型显式计入有限姿态偏差。

| 指标 | 100 μs 物理步长 | 50 μs 物理步长 |
| --- | ---: | ---: |
| 全程最大位置差（mm） | 28.3 | 28.3 |
| 8 s 后最大位置差（mm） | 0.0111 | 0.0111 |
| 8 s 后最大速度差（mm/s） | 0.00419 | 0.00422 |
| 全程最小原始接触力（N） | 9.58 | 9.78 |
| 全程最大原始接触力（N） | 10.1 | 10.1 |
| 最大离面间隙（mm） | 0 | 0 |
| 2 s 后最大力差（N） | 0.00121 | 0.00121 |
| 上一指令状态最大差（N m） | 0 | 0 |
| 组合映射最小奇异值 | 0.101 | 0.101 |
| 限幅样本数 | 0 | 0 |
| 计算耗时中位数（μs） | 231 | 233 |
| 最大计算耗时（μs） | 682 | 602 |
| 最大姿态偏差（rad） | 6.65e-05 | 7.05e-05 |

数学夹具通过 181 个平面退化状态核对，最大力矩差为 $2.13\times10^{-14}$；50 个完整七轴扰动状态的方向差分核对最大差为 $5.03\times10^{-13}$。实际控制器实例通过七个命令/24 个状态接口、生命周期与再激活、显式快照、指令顺序及输出一致性、重复时间、陈旧状态与腕部越限故障检查。见 [model_contract.txt](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_preload_startup/model_contract.txt)。

[离线接口报告](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_preload_startup/offline_contract.json)记录两套后端相同的控制器类型和库文件、七个物理转动关节、七轴 effort 指令及真实 URDF 的六个 TCP 标量接口。控制器库的直接依赖独立于 Gazebo。真实 FCI 通信、标定后的传感与工具负载、物理控制时序属于下一阶段设备验证。

源数据与验收报告：[主实验](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_preload_startup/final/fic1_validation.json)、[半步长](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_preload_startup/half_step_final/fic1_validation.json)、[无接触检查](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_preload_startup/no_contact/verification.json)、[步长对比](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_preload_startup/step_comparison.json)。各目录保存 `fic1_controller.csv`、`fic1_contact.csv`、生成的 URDF/世界/YAML 及实际运行配置。原离线适配结果保留在 `results/fic1_fr3_offline_hardware/`，其中启动峰值 21.0 N、最大离面间隙 0.459 mm 用作改进前对照；新结果目录独立保存本次输入与证据。

[复现检查脚本](../../scripts/fic1_seven_verify.py)同时验证两种物理步长与无接触运行；[provenance.json](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_preload_startup/provenance.json)保存既有 ODE、源码和运行输入的哈希。

[启动改进前后对照](https://github.com/ANCL/fr3_ws/blob/477cb60ae1ee4105173be87454563f52228ca5e3/results/fic1_fr3_preload_startup/startup_comparison.json)记录两种物理步长下的力峰降低与全程连续接触。

## 模型与结果预览

![七轴位置跟踪](../figures/fic1_fr3_preload_startup/position.png)

位置图的法向分量采用 $(p_z-0.200)$ 的微米偏差表示，便于查看柔顺接触的微小压缩。

![七轴接触力](../figures/fic1_fr3_preload_startup/contact_force.png)

滤波外力估计在启动时逐渐收敛，实际接触力与支撑指令保持正值。力图上下两幅采用相同数据：上图为 0–36 s 全程，下图放大 0–2 s。$f_c$ 为预载过渡力指令，水平 $f_d$ 为最终目标及既有 ODE 的反力。

![七轴测量状态场景](../figures/fic1_fr3_preload_startup/scene.png)

[七轴测量状态 GIF](../figures/fic1_fr3_preload_startup/motion.gif)以三倍速度回放全部七轴角度，重建官方运动学链，图中表面标记实际接触平面。[媒体核对](../figures/fic1_fr3_preload_startup/media_validation.json)记录帧数与运动学一致性。

| 检查量 | 预览 | 矢量图 |
| --- | --- | --- |
| 位置跟踪 | [PNG](../figures/fic1_fr3_preload_startup/position.png) | [PDF](../figures/fic1_fr3_preload_startup/position.pdf) |
| 速度跟踪 | [PNG](../figures/fic1_fr3_preload_startup/velocity.png) | [PDF](../figures/fic1_fr3_preload_startup/velocity.pdf) |
| 接触力与估计 | [PNG](../figures/fic1_fr3_preload_startup/contact_force.png) | [PDF](../figures/fic1_fr3_preload_startup/contact_force.pdf) |
| 加速度控制输入 | [PNG](../figures/fic1_fr3_preload_startup/control_input.png) | [PDF](../figures/fic1_fr3_preload_startup/control_input.pdf) |
| 七轴力矩 | [PNG](../figures/fic1_fr3_preload_startup/joint_torque.png) | [PDF](../figures/fic1_fr3_preload_startup/joint_torque.pdf) |
| 七轴速度 | [PNG](../figures/fic1_fr3_preload_startup/joint_velocity.png) | [PDF](../figures/fic1_fr3_preload_startup/joint_velocity.pdf) |
| 七轴位置 | [PNG](../figures/fic1_fr3_preload_startup/joint_position.png) | [PDF](../figures/fic1_fr3_preload_startup/joint_position.pdf) |
| 姿态保持与任务映射 | [PNG](../figures/fic1_fr3_preload_startup/posture.png) | [PDF](../figures/fic1_fr3_preload_startup/posture.pdf) |
| ODE 直接比较差异 | [PNG](../figures/fic1_fr3_preload_startup/ode_difference.png) | [PDF](../figures/fic1_fr3_preload_startup/ode_difference.pdf) |

图中文字采用 LaTeX，单栏宽 3.50 in，双栏宽 7.16 in。FIC1 使用固定增益和真实法向。来源、决策与复现状态保存在[中文交接记录](../handoff/1121-3-fic1-preload-startup/PROGRESS.md)。
