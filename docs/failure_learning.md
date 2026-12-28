# 从失败轨迹学习下一步怎么处理

问题是「在失败前最后一次观测时，应该等待定位、让行，还是重新选点？」。每次复盘只给一个**高层动作**打标签。失败原因、当时的速度指令和后续脱困都不是专家答案。

## 从原始记录到标注

Web 桥会为脱困、等待 TF、快速拒绝、无观察点、返程受阻、点选导航被拒或执行失败等事件保存 `flight_*.jsonl`。重复心跳不另算；同一原因再次出现或升级脱困等级会另记。记录器保留最近 60 秒，快照共用 500 MiB 滚动配额。先把获准使用的快照复制到本地，按场景分目录，保留原文件；同一布局的相邻轮次用同一个场景名。

在仓库根目录运行，只需 Python 3.10 标准库：

```bash
python3 -m web.backend.failure_learning collect lab ./logs/lab lab.csv
python3 -m web.backend.failure_learning collect hall ./logs/hall hall.csv
```

每行一个失败事件。按 `source` 和 `line`（从 1 开始）回看 JSONL，结合该次地图、传感器记录或现场录像判断。只填 CSV 的 `action` 列：

| 标签 | 专家希望采取的动作 |
| --- | --- |
| `wait_tf` | 等定位或坐标变换恢复 |
| `yield` | 等动态障碍离开 |
| `replan` | 换路径或目标 |
| `stop` | 停止任务并检查 |
| `continue` | 维持原计划 |

证据不足就留空。例如，仅有 `clear` 说明触发了脱困，不能说明应该清图。快照不含原始扫描和图像；`cmd_vx`、`cmd_wz` 是最后收到的指令（m/s、rad/s），不是实测速率。`collision_predictions` 是窗口内路径跟踪和原地转向的碰撞预测告警数，不是实际碰撞数。距离单位为 m，`moved_m` 是窗口首末有效端点之间的地图平面位移，不能单独证明打滑。

同一事件可能出现在多个快照中，按 `event_id` 保留观测条数最多的一份；旧日志用时间戳和失败原因识别。每个样本只取失败行**之前**最多 2 秒的记录，遇到前一次失败、探索或点选目标切换、模式变化或墙钟回退就截断。探索器切换目标时，Web 桥立即记一条 `goal_sent`；旧快照按观测中的目标变化分段，无法识别两次采样之间已结束的目标。

`start/end/timestamp` 是记录器墙钟秒；`ros_time` 是最后一条观测为周期采样时的 ROS 秒，仿真时可能与墙钟不同。`samples=0` 留档但不参与学习。

## 整个场景留出，逐例核对

```bash
python3 -m web.backend.failure_learning evaluate hall lab.csv hall.csv
```

这里用 `lab` 的已标注样本预测 `hall`。每次传入各轮 CSV 即可合并经验，原始日志不变；采集命令拒绝覆盖已有 CSV，评估命令拒绝重复事件。新一轮若包含旧快照，先按 `event_id` 去重并保留已有标注。

基线模型是 1 近邻：按位姿是否缺失、是否出现 TF 报错、是否有碰撞预测告警、障碍距离、目标距离、位移和速度指令的归一化欧氏距离，检索最相似的训练样本 `match`，取其专家动作作为 `prediction`。缺测单独编码。场景名、坐标、失败原因和留出标签不参与匹配。

看 `correct / scored`（与专家一致）和 `majority_correct / scored`（总选训练集最常见动作）。留出场景无标签时只看逐例预测，不能报准确率。相邻失败可能相关，指标按事件计，不能当作独立任务的成功率。

这是 DAgger 式的离线纠正与聚合，不向 ROS 发命令。预测是否能提高到达率、减少碰撞，仍需在独立场景按原导航验收标准比较。

## 验证范围

四次四档仿真中，第五点导航失败；从实际快照聚合 4 条不同事件，各有 18、19、19、18 个失败前样本。它们来自同一布局，不能拆成跨场景留出集，也没有专家标签。另一次三档 `replay3` 中，Web 桥自动截取 26 份快照，另有一份手动快照。用 `collect` 跨文件去重后仍是 26 个事件：12 次进入脱困、12 次快速拒绝、2 次动作失败。108.30 s 的脱困记录有 14 条事前观测、1 条碰撞预测，最近水平激光尚有 1.16 m；[局部图回放](mapping_trials.md#tracking)却显示近处低箱。仅看雷达距离或连续失败数就给出「继续」标签，会教错动作。这组也留空待标注。

单元测试用 3 个已标注训练事件和 2 个留出事件验证检索、去重、拒绝标签泄漏和多数动作对照。两项检查只验证采集与评估流程。

## 设计参考

2026-12-26 查阅 GitHub 源码与问题单，仅参考方法，未引入其运行时：

- [HumanCompatibleAI/imitation](https://github.com/HumanCompatibleAI/imitation/blob/e5ef18806c449ca47153b494a02471c5e2ae3a14/src/imitation/algorithms/dagger.py)（MIT，默认分支最近提交 2025-01-07）：逐轮聚合专家示范；依赖 PyTorch、Stable-Baselines3，[#725](https://github.com/HumanCompatibleAI/imitation/issues/725) 讨论与行为克隆训练器耦合过深。
- [LeRobot](https://github.com/huggingface/lerobot/blob/main/src/lerobot/rollout/strategies/dagger.py)（Apache-2.0，2026-12-26 仍有推送）：区分自主记录和人工干预；[项目要求](https://github.com/huggingface/lerobot/blob/main/pyproject.toml) Python ≥3.12。[#4626](https://github.com/huggingface/lerobot/issues/4626) 讨论完整任务边界；这里保留源轨迹和事件行号，不把每张滚动快照算成独立任务。
