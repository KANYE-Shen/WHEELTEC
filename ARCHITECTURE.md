# WHEELTEC v2 · 架构与验收契约

`main` 用两阶段取代旧版 8766 网关架构。**地图回答哪里可走，位姿图回答自己在哪，实时障碍回答此刻能不能动。** 三种数据不能互相替代。历史取舍与已知失败见[复盘](docs/HISTORY.md)。

## 一张图看清数据流

```text
仿真适配器 / RDK 驱动
  /odom + /imu/data_raw ───→ EKF ───→ /odom_combined
  /scan + /perception/person_boxes ─→ DynamicMask ─→ /scan_static
  深度原图 ─┬─→ AstraObstacleFilter ────────────────→ /fusion/obstacle_points（含动态）
            └─→ DynamicMask → 深度静态图 → Filter ──→ /fusion/static_points

阶段一   /scan_static → motion_gated_slam → /map_slam + 位姿图节点
         /map_slam + 静态深度关键帧 → PoseGraphMapFuser → /map → 保存融合栅格
         /map → Explorer → /explore/navigation_map → Nav2 全局代价地图
阶段二   .yaml + .pgm → map_server → /map；.posegraph + .data → SLAM Toolbox 定位
         网页 → /navigate_to_pose → Nav2 → /cmd_vel_nav

两阶段   /cmd_vel_nav + /cmd_vel_teleop + /e_stop → mux → /cmd_vel_mux
         /cmd_vel_mux + 原始雷达 + 实时点云 → collision_monitor → /cmd_vel → 底盘
```

实际装配入口：[仿真](sim/launch/sim_stack.launch.py) · [RDK](robot/launch/robot_stack.launch.py) · [Web 桥](web/backend/bridge.py)。感知容器与 Nav2 容器分开；需要 transient-local 端点的部分组件不启用进程内通信，不能把整条链称为“零拷贝”。

## 接口相同，来源不同

| 数据 | 约定和使用者 |
| --- | --- |
| TF、里程计、IMU | `map → odom_combined → base_footprint → base_link`，再到 `laser`、相机和 `gyro_link`。`/odom`、`/odom_combined` 为 `nav_msgs/Odometry`；`/imu/data_raw` 为 `sensor_msgs/Imu`，30 Hz EKF 用 IMU 的偏航角和角速度。 |
| 雷达 | `/scan`、`/scan_static`：`sensor_msgs/LaserScan`，10 Hz、540 束、150°–180° 盲区。静态流抑制离群点和新鲜检测框内的动态回波；碰撞监测仍吃原始流。 |
| 深度 | `/camera/depth/image_raw`、`/camera/depth/image_static`：`sensor_msgs/Image`，320×240、`16UC1` 毫米；`/camera/depth/camera_info` 提供内参。仿真 15 Hz，RDK 请求 30 Hz；深度 <0.60 m 不可靠，禁止用深度射线清除 0.65 m 内障碍。 |
| 彩色 | `/camera/color/image_raw`：640×480；仿真由 320×240 缩放。板端请求 MJPEG 30 Hz，预览使用 `/camera/color/image_raw/compressed`（`sensor_msgs/CompressedImage`）。常驻订阅，按需向浏览器转发。实际帧率要单独测。 |
| 行人框 | `/perception/person_boxes` 是 `std_msgs/String` 中的 JSON：`stamp`、`frame_id=camera_depth_optical_frame`、`boxes[{u1,v1,u2,v2,score,depth_m}]`。仿真由模型位置投影；RDK 原生路径走 JPEG 归一化 → `/image_jpeg` → NV12 → 检测 → [桥接](robot/scripts/bpu_person_bridge.py)。看到彩色帧不代表检测器工作。 |
| 融合 | `/fusion/obstacle_points`、`/fusion/static_points`：`sensor_msgs/PointCloud2`；静态图要抑制行人，局部避障要留住行人。`/fusion/floor_ranges` 用于补扫覆盖；`/fusion/floor_drop_ratio` 是地面落差提示，不是防坠制动。 |
| 地图 | `/map_slam`、`/map`、`/explore/navigation_map` 均为 `nav_msgs/OccupancyGrid`。融合器按采集时间查里程计，深度关键帧尽量锚定图节点，回环后重投影。探索代价只加在可用格；恢复不改原图，不把未知或已占据格当作空地。 |
| 探索和控制 | `/explore/{start,stop,save_map,reset_map}` 用 `std_srvs/Trigger`，`/explore/status`、`/explore/events` 用 JSON；`/plan` 为 `nav_msgs/Path`，`/initialpose` 为 `PoseWithCovarianceStamped`。速度为 `geometry_msgs/Twist`，`/e_stop` 为 `std_msgs/Bool`。 |

[传感器和硬件外参快照](docs/robot_inventory.md) · [静止门限的由来](src/wheeltec_slam/README.md) · [融合源码](src/wheeltec_fusion/src/) · [选点与状态机](src/wheeltec_explore/wheeltec_explore/)

## 每次状态转换要证明什么

- **启动与重绘**：仿真用 ROS 仿真时间。RDK 用系统时间，建图 SLAM 默认 `start_paused: true`，待命 TF 可用不等于地图已建立。重绘按顺序请求地面、融合、可用的 EKF、SLAM 和可用的代价地图服务；超时或失败不得继续启动运动。服务可能已部分生效，界面保留旧图仅用于诊断。新图要等新扫描。
- **选择与等待**：向量化距离场、连通性和可见性选点。目标覆盖率 0.95 是选择补扫任务的参数，不是终态保证。`WAIT` 的 `wait_cause` 区分近处候选行人、绕行路线、穿越通道和临时屏蔽目标；`RECHECK` 只在有疑似残留且有安全观察点时重看。L1–L3 恢复与等待是不同状态。默认不返航。
- **阶段一脱困的限制**：[L2 后退](src/wheeltec_explore/wheeltec_explore/explorer_node.py)在后向扇区有有限读数、最小值 >0.28 m 等条件下可请求后退 0.22 m。雷达扫描面高约 0.161 m，可能跨过低箱；深度相机朝前。清除代价地图的异步请求也不保证已经获得新观测。不能把“后方通畅”提示当成整段车身净空证明，见[仿真反例](docs/HISTORY.md#trials)。
- **保存与重载**：`COMPLETED` 要结合 `reason` 和 `saved_prefix` 解释。时间用尽、巡检结束、手动存图、返航成功/受阻均可能结束一轮。内置启动器要求同名四文件非空才允许载入；另核对是否同一轮及是否能冷启动。自定义仅用地图服务器的客户端仍可读 YAML/PGM 对。
- **定位**：切换时 Web 桥停止自己启动的进程组，再启动另一套 launch；不是 AMCL 自动全局重定位。默认按已知起点初始化。Stage 2 行为树 2 Hz 重规划、等待让行；不盲退、不盲转。急停锁优先级 255，遥控 100，导航 50。硬件驱动超时补丁依赖实际安装版本。
- **失去依赖**：缺 `twist_mux` 用离线备用仲裁；缺 STVL 时 RDK 转为 `ObstacleLayer`。它不提供同样的体素衰减，不能据此宣称动态清障等效。BPU 缺包或关闭不应阻断压缩预览。仅有 Web 服务不能证明栈、传感器或导航就绪。

## 8080 数据契约

`/api/health` 报告桥进程状态；`/api/preflight` 看 TF、雷达、彩色帧、导航动作接口等。TF 超过 ROS 当前时间 ±1 s 不展示为有效；导航接口可见不代表每个生命周期节点均已激活。`/api/maps` 列出地图，`/api/mode`、`/api/reset_map`、`/api/self_heal` 会改变运行状态。

`/ws` 复用约 10 Hz JSON 遥测、命令和二进制帧。地图为小端 `<BIIIffff`（标识 1、修订号、宽、高、分辨率、原点 x/y/yaw，共 29 字节）后接**整张** PNG，仅在修订号改变时重发；不是按像素增量。`map_ready=false` 使旧图与迟到的旧 PNG 失效。标识 2 后接 JPEG。`/cmd_vel` 表示指令，不能替代实际轮速或独立停稳证据。

<a id="gates"></a>
## 仿真门槛和发布边界

[运行方法](docs/DEVELOPER_WORKFLOW.md#simulation)。[M3 评分器](sim/eval/verify_explore_m3.py)要求在预算内结束、至少 5 个规划样本且均值 <20 ms、凝视 ≥2、四文件非空、零足迹重叠。设计期望 <15 ms/次与脚本的**均值**门槛不同。下表是附加条件：

| 档位 | 实际脚本条件 | 另须保留的设计目标 |
| --- | --- | --- |
| 1 细腿 | 墙距 P95 ≤8 cm，腿召回 ≥90% | 6×6 m 细腿、三脚架和悬空桌面 |
| 2 地杂 | 墙距 P95 ≤8 cm，腿 ≥85%，地杂 ≥90%，俯仰中位数与 1.5° 相差 <0.25° | 原架构要求地杂 100%；90% 只够脚本通过 |
| 3 动态 | 墙距 P95 ≤8 cm，地杂 ≥85%，鬼影 <0.5%，3 个行人均有 >1 m 活动范围 | 静态图去人，同时保留动态避障 |
| 4 综合 | 墙距 P95 ≤10 cm，腿/地杂各 ≥85%，鬼影 <1%，行人条件同上 | 8×8 m，外参误差 1.5°、雷达丢束 3%、滑移噪声系数 1.0；必须继续做 M4 |

[M4](sim/eval/verify_e2e_m4.py) 先跑第四档建图，再冷启动重载**原图**。核对 PNG、PGM、元数据和五点净空 >0.24 m。每个目标要求 Nav2 成功、看见路径，地图 TF 误差和模拟世界误差**各 <0.15 m**。世界坐标按固定出生点平移，在动作完成时刻 ±100 ms 内找最近真值；缺样不能通过。第六次运动中急停，要求 ≤2 s 取消并停稳、快照可读、整段零重叠、无残留进程组。

[退出检查](sim/eval/launch_health.py)在试验中检查服务掉线和子进程异常，结束后重读包含清场过程的日志。父进程退出和进程组已空不能抵消子进程崩溃或 SIGKILL。

[指标](sim/eval/metrics.py)里的重叠是矩形底盘与几何体逐样本相交，行人按名义余弦轨迹计算；不等同物理接触传感器或独立事故次数。墙距为沿墙面采样到最近占据格的距离 P95。不能把一组离线测试或单次仿真当成部署许可。
