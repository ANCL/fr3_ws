# FR3 IAC1 tracking 实机对齐进度

- 日期 2026-11-25，America/Edmonton。
- 状态为双语方案已更新，等待用户审核。审核分支为 `codex/fr3-iac1-tracking-alignment`。
- [中文方案](../../reports/zh-cn/experiment-alignment.md) · [英文方案](../../reports/experiment-alignment.md)
- 上一版 hybrid 方案与暂停记录见[历史交接](../1123-1-fr3-experiment-alignment/PROGRESS.md)。

## 已完成的核查

- CSV 五次参考经逐样本重建，匹配接触后 +100 mm、10 s 设定。接触后 4 N、比例增益 0.2 的压缩指令与日志吻合。
- 用七轴正运动学从法兰构造软件 EE 和球心。首帧球面间隙 +2.14 mm，首次确认接触时 −0.118 mm。
- 理想贴台的 100 mm 路径以 1001 点做逆解。关节 4 在约 93 mm 达到 0.30 rad 偏移限值，终点约 0.324 rad。仿真实施保留原实验限值和完整参考。
- 本阶段完成静态核查和文档，Gazebo 试验在获批后实施。

## 输入文件

| 本地来源 | SHA-256 |
| --- | --- |
| `/home/zichen24/Downloads/020.csv` | `626cea7481a7ac4e9b0cd0d9e21dcb4666ef056c7f28f448728646c7bd2811b9` |
| `/home/zichen24/Downloads/cartesian_iac1_tracking_control.conf` | `1997b1b4b7fd67e4eb0126fee59a56cc383ad7c5d87a47f0905b0badc7c574bd` |

审核后按 [PLAN.md](PLAN.md) 开始实现，使用上述附件校验值冻结对照数据。
