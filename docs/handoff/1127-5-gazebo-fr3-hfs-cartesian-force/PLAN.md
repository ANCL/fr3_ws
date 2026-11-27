# HFS 笛卡尔力仿真计划

- 在当前官方夹爪与 25 mm 球头 HFS 场景中运行 `fr3_joint_controller/CartesianForceController`。
- 优先复用解析接触和 `Fic1Hardware` 的力估计，保持原控制器源码与默认力参数。
- 验收包括启动与接口占用、去皮至终止的状态轨迹，以及控制器力反馈与仿真接触反力的对照。
- 保存 ROS 包、CSV、图和验证指标，提供一键启动方式、中英文报告及 README 入口。
