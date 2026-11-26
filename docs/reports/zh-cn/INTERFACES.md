# 控制与动力学接口

[English](../INTERFACES.md) · [仿真基线](../../zh-cn/README.md)

本文记录安装球头前的官方 Gazebo 基线。当前仿真使用[球头接触后端](sphere-tool.md)。

| 量 | 访问方式 | 单位 / 坐标系 | 物理含义与限制 |
|---|---|---|---|
| 关节位置 $q$、速度 $\dot q$ | `fr3_joint1` … `fr3_joint7` 的 `/position`、`/velocity`；`/joint_states` | rad、rad/s；URDF 关节轴 | Gazebo 的实际关节位置和速度 |
| 关节力矩状态 | 七个 `/effort` 状态接口；`/joint_states.effort` | N m；URDF 关节轴 | Gazebo 关节传递力矩沿关节轴投影，不是命令力矩副本 |
| 力矩命令 | 七个 `/effort` 命令接口 | N m；URDF 关节轴 | 不含重力补偿的控制器力矩 |
| Franka 状态 | `fr3/robot_state` 上的 `FrankaRobotState` 语义组件；官方状态广播器 | SI 混合量；坐标系见消息头 | 合成 `franka::RobotState`，不是完整 FCI 网络模拟器 |
| 模型 | `fr3/robot_model` 和 `fr3/robot_state` 上的 `FrankaRobotModel` | 见下列各项 | 用无工具描述 URDF 构造的离线 libfranka 模型 |
| 末端位姿 | `getPoseMatrix(kEndEffector)`；16 个 `0` … `15` 的 `/cartesian_pose_state`；`O_T_EE` | 平移 m；旋转无量纲；基坐标系 O | 列优先齐次矩阵；该后端工具及刚度变换为单位矩阵 |
| 末端速度 | $V_O=J_O\dot q$；合成状态的 `O_dP_EE_d`、`O_dP_EE_c` | m/s、rad/s；O | 仿真中上述期望/命令字段复制模型测量速度 |
| Jacobian | `getZeroJacobian(kEndEffector)` / `getBodyJacobian(...)` | 线速度块 m/rad；角速度块无量纲 | $6\times7$，列优先；分别在基系 O 和指定体坐标系表达 |
| 惯性矩阵 | `getMassMatrix()` | kg m²；关节空间 | $7\times7$，列优先；模型量 |
| 重力与科里奥利项 | `getGravityForceVector()`、`getCoriolisForceVector()` | N m；关节空间 | $g(q)$ 和 $c(q,\dot q)=C(q,\dot q)\dot q$，不是完整 $C$ 矩阵 |
| 估计外力/力矩 | `O_F_ext_hat_K`、`K_F_ext_hat_K`；六个 `fr3_tcp/force.*`、`torque.*` | N、N m；O 或 K | 力矩残差估计，不是 Gazebo 接触力真值；TCP 标量接口在 K 系表达 |

## 力矩与重力
世界重力保持开启。Gazebo 装饰后端使用仿真 URDF 和 Pinocchio 计算重力，在被包装接口写入之后叠加：

$$\tau_{\mathrm{Gazebo}}=\tau_{\mathrm{controller}}+g_{\mathrm{simulation}}(q).$$

官方关节阻抗控制器只输出刚度和阻尼力矩。未来控制器若再次加重力，将产生重复补偿。动力学接口另用无工具描述 URDF 构造 Franka 模型；后续实验前须核对工具、负载和惯性一致性。

合成 Franka `tau_J` 被设置为 $g(q)+c(q,\dot q)$，不含实际加速度或接触；它与 Gazebo 传递力矩不同。`tau_J_d` 保持零，不反映正在执行的阻抗命令。期望关节及笛卡尔状态复制测量值。错误/接触标志、负载和通信成功率使用默认值，不能据此判断真实感知或 FCI 健康状态。

## 外力、符号及参考点
后端从传递力矩减去模型重力、科里奥利项和有限差分加速度对应的惯性项，经 5 Hz 低通后求解 Jacobian 转置的最小二乘问题。参考点是模型末端/刚度点。在单位工具变换下，EE、法兰和 K 重合，但基系与末端朝向通常不同。O 到 K 的转换分别旋转力和力矩；若改参考点，还需要力矩平移项，本次单位工具仿真不验证这种情况。

已知外力测试确认本固定版本基础后端采用反作用符号：世界系 +Z 30 N 对应 O 系 Z 估计中位数 −30.0 N。O 为 `fr3_link0`，K 为 `fr3_link8`；力与力矩的旋转以及无负载 TF/模型位姿已数值核对，施加外力已清除。当前真实后端按 URDF 传感器声明导出六个 TCP 标量状态，两套基础接口均采用 K 系。[FIC1 适配器](../../zh-cn/fic1-offline-hardware.md)将 Gazebo 估计外力统一为环境施加于机器人的方向，同时沿用真实后端的官方模型/状态 ABI。后续设备实验验证物理传感标定与滤波。

## 时间与迁移限制
官方世界物理步长为 1 ms，配置要求基于仿真时间的 1000 Hz 控制更新。阻抗运行关节时间戳中位间隔为 1 ms，存在重复时间戳和最大 19 ms 间隔，实测仿真/墙钟速度约 0.842。墙钟运行速度、ROS 话题接收频率和硬实时性能各不相同；已在运行验收记录 `/clock`、关节时间戳和控制器管理器 1000 Hz 参数。

项目控制器应使用语义组件访问模型/状态，不自行把接口 double 强制转换。Gazebo 激活成功不能证明实机兼容、碰撞保护、力矩限制、网络截止时间、实时内存行为或控制安全。本部署不连接实机。

## 源码依据
- `src/franka_ros2/franka_gazebo/franka_gazebo_hardware/src/franka_gazebo_hardware_interface.cpp`：状态合成、残差、接口导出和重力叠加。
- `src/gz_ros2_control/gz_ros2_control/src/gz_system.cpp`：传递力矩投影。
- `src/franka_ros2/franka_semantic_components/include/franka_semantic_components/franka_robot_model.hpp`：模型 API 和单位。
- `src/franka_ros2/franka_example_controllers/src/fr3/model_example_controller.cpp`：官方语义组件访问示例。
- `src/franka_ros2/franka_gazebo/franka_gazebo_bringup/config/franka_gazebo_controllers.yaml`：更新率和官方增益。
