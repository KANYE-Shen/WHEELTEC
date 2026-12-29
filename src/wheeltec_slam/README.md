# 建图时，定位不能等整张地图画完

仿真和 RDK 建图使用 [motion_gated_slam](src/motion_gated_slam.cpp)。Nav2 跟踪路径需要随扫描推进的 `map → odom_combined`，不需要每帧重画栅格。冷启动定位另用原生 `localization_slam_toolbox_node`。

## 三个不同的时间

1. **采集**：`scan_queue_size: 3` 只管等 TF 的扫描。就绪回调可能在 TF 监听线程上执行，因此只交出最新一帧。匹配线程串行取走，丢弃乱序帧、重置前的帧和已等过 0.25 s 的帧。变慢时跳过中间帧，不把过时轨迹排到几秒后。
2. **定位**：首次成功匹配后，门限内的静止观测也能确认当前变换。沿用 SDK 的 TF 时间戳（扫描源戳 + 0.25 s）；暂停、断流或取不到里程计时不续时。不能用每秒收到多少条 TF 判断定位有多新。
3. **栅格**：每 0.5 s 给融合器一次刷新机会，地图保留快照中末次入图的源戳。按当时的校正位姿投射射线，不让匹配等待整图重建。[ScanGrid](include/wheeltec_slam/scan_grid.hpp) 使用 Karto 原生穿越和命中计数；边界、原点和既有校正位姿都相同时才追加，否则完整重算。重绘或换图后旧快照不能回写。

Humble [SLAM Toolbox 2.6.10](https://github.com/SteveMacenski/slam_toolbox/blob/2.6.10/src/slam_toolbox_common.cpp) 的 `configure()` 会直接启动持有匹配锁的制图循环。这里用它的初始化接口、匹配、优化、序列化和 TF 发布，只替换任务调度。升级 SDK 时一起核对初始化与线程退出顺序。[大图压力与停车回放](../../docs/mapping_trials.md#tf-freshness)

## 为什么外层距离为 0？

- `minimum_travel_distance: 0.0` 让纯转动通过 Humble 的外层筛选。非零值会在启动时被拒绝。
- [MotionGate](include/wheeltec_slam/motion_gate.hpp) 接受首个有限位姿，此后相对**上次成功入图**的里程计位姿，平移 ≥0.03 m **或**转向 ≥0.1 rad 才进入下一次匹配。转角处理 ±π 环绕。失败不推进基准。成功反序列化或重绘后清掉上次位姿。
- 门限判断的是输入位姿。若停车时 IMU 漂过 0.1 rad，仍会误入图，因此 RDK 在 [EKF 输入端](../../docs/slip.md)校正停车漂移。

[2026-10-31 原始 SDK 对照](https://github.com/KANYE-Shen/WHEELTEC/blob/2ca3d0e19e02403756387d5709cf16b8dd1925b9/setup/verification/2026-10-31-debug-map-reset-and-slam.md)：在 2.6.10 上，同一静止输入由 19 帧降到 1 帧，转向和平移仍入图。短测 50/50 后，延长观察仅 71/99 可用；不能只归因于计算慢。在特定相位下，队列 1 交付 0 帧，队列 3 交付 1 帧、200 条 TF，源年龄最大 0.075 s。这解释的是门限和队列的来历，不能替代 v2 闭环。

[板端配置](../../robot/config/slam_rdk.yaml)额外启用 `start_paused`，阻止桌面入图，用独立的单位变换维持初始待命 TF。[仿真配置](../../sim/config/slam_v2.yaml)默认不暂停。重绘时停止待命 TF，清空队列和图，发布 1×1 未知占位图；等到重置后的有效扫描才重新建立原点并发布定位。Web 还须协调融合、地面等服务；SLAM 返回成功只覆盖其中一步。

按[开发流程](../../docs/DEVELOPER_WORKFLOW.md#setup)准备依赖，在仓库根目录运行 `bash tools/check.sh`，覆盖 [C++ 门限](test/test_motion_gate.cpp)、[增量与全量栅格逐格对照](test/test_scan_grid.cpp)、[真实节点的转向、源戳、重绘和关闭](test/test_slam_shutdown.py)以及[两端配置](../../robot/tests/test_robot_configs.py)。有调度改动时再跑大图时序与 M4 原图重载。
