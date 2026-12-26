# 为什么外层距离为 0，机器人静止时却不会反复入图？

仿真和 RDK 在建图阶段都使用 [motion_gated_slam](src/motion_gated_slam.cpp)，复用 Humble 的异步 SLAM Toolbox。定位阶段另用原生 `localization_slam_toolbox_node`。只改外层平移阈值会让原地转向的观测消失。

- `minimum_travel_distance: 0.0` 让纯转动通过 Humble 的外层筛选。非零值会在启动时被拒绝。
- [MotionGate](include/wheeltec_slam/motion_gate.hpp) 接受首个有限位姿，此后相对**上次成功入图**的里程计位姿，平移 ≥0.03 m **或**转向 ≥0.1 rad 才进入下一次匹配。转角处理 ±π 环绕。失败不推进基准。成功反序列化或重绘后清掉上次位姿。
- `scan_queue_size: 3` 给等待 TF 的扫描留出有界缓冲。不能通过无限排队、重写源时间或放宽 TF 健康阈值消除报警。

[2026-10-31 原始 SDK 对照](https://github.com/KANYE-Shen/WHEELTEC/blob/2ca3d0e19e02403756387d5709cf16b8dd1925b9/setup/verification/2026-10-31-debug-map-reset-and-slam.md)：在 2.6.10 上，同一静止输入由 19 帧降到 1 帧，转向和平移仍入图。短测 50/50 后，延长观察仅 71/99 可用；不能只归因于计算慢。在特定相位下，队列 1 交付 0 帧，队列 3 交付 1 帧、200 条 TF，源年龄最大 0.075 s。这解释的是门限和队列的来历，不能替代 v2 闭环。

[板端配置](../../robot/config/slam_rdk.yaml)额外启用 `start_paused`，在首帧前阻止桌面入图，并用独立的单位变换维持待命 TF。[仿真配置](../../sim/config/slam_v2.yaml)默认不暂停。重绘清空队列和图、拒绝早于重置时刻的扫描、发布 1×1 未知占位图，并从下一帧重新建立原点。Web 还须协调融合、地面等服务；SLAM 返回成功只覆盖其中一步。

按[开发流程](../../docs/DEVELOPER_WORKFLOW.md#setup)准备依赖，在仓库根目录运行 `bash tools/check.sh`，覆盖 [C++ 门限](test/test_motion_gate.cpp)和[两端配置约束](../../robot/tests/test_robot_configs.py)。修改 SDK、队列或重绘时，另做相位、原地转向和保存后重载验证。
