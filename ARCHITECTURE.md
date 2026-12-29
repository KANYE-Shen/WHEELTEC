# WHEELTEC v2 · 架构与验收契约

`main` 用两阶段取代旧版 8766 网关架构。**地图回答哪里可走，位姿图回答自己在哪，实时障碍回答此刻能不能动。** 三种数据不能互相替代。历史取舍与已知失败见[复盘](docs/HISTORY.md)。

## 一张图看清数据流

```text
仿真适配器 / RDK 驱动
  /imu/data_raw → RDK 由 /odom 确认静止后校正 → /imu/stationary_corrected
  /odom + IMU（仿真原始、RDK 校正）+ 可选 /vision/vo 的速度 → EKF → /odom_combined
  可选   配准 RGB-D → rgbd_odometry → /vision/vo
         配准 RGB-D + /scan_static + EKF 位姿 → RTAB-Map → /vision/map + /vision/info
  /scan + /perception/person_boxes ─→ DynamicMask ─→ /scan_static
  深度原图 ─┬─→ AstraObstacleFilter ────────────────→ /fusion/obstacle_points（含动态）
            └─→ DynamicMask → 深度静态图 → Filter ──→ /fusion/static_points

阶段一   /scan_static → motion_gated_slam → /map_slam + 位姿图节点
         /map_slam + 静态深度关键帧 → PoseGraphMapFuser → /map → 保存融合栅格
         /map + /scan → explorer_node → /explore/navigation_map → Nav2 全局代价地图
阶段二   .yaml + .pgm → map_server → /map；.posegraph + .data → SLAM Toolbox 定位
         /map + /scan → traffic_map → /explore/navigation_map → Nav2 全局代价地图
         网页 → /navigate_to_pose → Nav2 → /cmd_vel_nav

两阶段   /map + /scan + /fusion/obstacle_points → Nav2 局部代价地图
         定位时额外叠加 /explore/navigation_map 中的近期行人预测区域
         /cmd_vel_nav + /cmd_vel_teleop + /e_stop → mux → /cmd_vel_mux
         /cmd_vel_mux + 原始雷达 + 实时点云 → collision_monitor → /cmd_vel → 底盘
```

实际装配入口：[仿真](sim/launch/sim_stack.launch.py) · [RDK](robot/launch/robot_stack.launch.py) · [Web 桥](web/backend/bridge.py)。感知容器与 Nav2 容器分开；需要 transient-local 端点的部分组件不启用进程内通信，不能把整条链称为“零拷贝”。

## 接口相同，来源不同

| 数据 | 约定和使用者 |
| --- | --- |
| TF、里程计、IMU | `map → odom_combined → base_footprint → base_link`，再到 `laser`、相机和 `gyro_link`。`/odom`、`/odom_combined` 为 `nav_msgs/Odometry`。30 Hz EKF 使用 IMU（`sensor_msgs/Imu`）偏航角和角速度。硬件模式在感知容器内[校正停车漂移](docs/slip.md)，只发给 EKF；搬动检测与诊断仍读原始流。 |
| 雷达 | `/scan`、`/scan_static`：`sensor_msgs/LaserScan`，10 Hz、540 束、150°–180° 盲区。静态流抑制离群点和新鲜检测框内的动态回波；碰撞监测仍吃原始流。 |
| 深度 | `/camera/depth/image_raw`、`/camera/depth/image_static`：`sensor_msgs/Image`，320×240、`16UC1` 毫米；`/camera/depth/camera_info` 提供内参。仿真 15 Hz，RDK 请求 30 Hz；深度 <0.60 m 不可靠，禁止用深度射线清除 0.65 m 内障碍。 |
| 彩色 | `/camera/color/image_raw`：640×480；仿真由 320×240 缩放。板端请求 MJPEG 30 Hz，预览使用 `/camera/color/image_raw/compressed`（`sensor_msgs/CompressedImage`）。常驻订阅，按需向浏览器转发。实际帧率要单独测。 |
| [可选视觉](docs/slip.md#vision) | 以 `/camera/color/camera_info` 与已配准 RGB-D 估计 `/vision/vo`（`nav_msgs/Odometry`）。原 EKF 只接收视觉 vx、vy，速度创新门限 3.0。视觉跟踪丢失时不发空里程计。RTAB-Map 通过 `/vision/info` 报告回环，独立栅格 `/vision/map` 的坐标系是 `vision_map`。两视觉节点不发 TF。 |
| 行人框 | `/perception/person_boxes` 是 `std_msgs/String` 中的 JSON：`stamp`、`frame_id=camera_depth_optical_frame`、`boxes[{u1,v1,u2,v2,score,depth_m}]`。仿真由模型位置投影；RDK 原生路径走 JPEG 归一化 → `/image_jpeg` → NV12 → 检测 → [桥接](robot/scripts/bpu_person_bridge.py)。看到彩色帧不代表检测器工作。 |
| 融合 | `/fusion/obstacle_points`、`/fusion/static_points`：`sensor_msgs/PointCloud2`；静态图要抑制行人，局部避障要留住行人。`/fusion/floor_ranges` 用于补扫覆盖；`/fusion/floor_drop_ratio` 是地面落差提示，不是防坠制动。 |
| 地图 | `/map_slam`、`/map`、`/explore/navigation_map` 均为 `nav_msgs/OccupancyGrid`。融合器按采集时间查里程计，深度关键帧尽量锚定图节点，回环后重投影。实验室建图用 2 m 回环搜索窗（各轴 ±1 m），仿真单独按 EKF 航向误差标定扫描匹配角度惩罚，见[误回环复现](docs/mapping_trials.md)。行人通道代价只加在可用格；恢复不改原图，不把未知或已占据格当作空地。 |
| 探索和控制 | `/explore/{start,stop,save_map,reset_map}` 用 `std_srvs/Trigger`，`/explore/status`、`/explore/events` 用 JSON；`/plan` 为 `nav_msgs/Path`，`/initialpose` 为 `PoseWithCovarianceStamped`。速度为 `geometry_msgs/Twist`，`/e_stop` 为 `std_msgs/Bool`。 |

[传感器和硬件外参快照](docs/robot_inventory.md) · [静止门限的由来](src/wheeltec_slam/README.md) · [融合源码](src/wheeltec_fusion/src/) · [选点与状态机](src/wheeltec_explore/wheeltec_explore/)

## 一张底图，两种时效

- **实时障碍**：两阶段局部静态层都读 `/map`，叠加实时雷达和未掩膜的深度点。全局也启用雷达观测。Humble 1.1.20 的 ObstacleLayer 在坐标变换后按**观测源**过滤高度；两层都要显式配置 `obstacle_layer.scan.max_obstacle_height`，否则默认 0 m 会滤掉离地 16.1 cm 的回波。水平雷达看不见下方的低箱。独立的碰撞监视器仍直接读原始输入。
- **通道历史**：建图由 `explorer_node`、定位由 `traffic_map` 从雷达弧段累计轨迹。相邻候选延展约 30 cm 才形成通道，保留 100 s，只在 `/explore/navigation_map` 的可用格加 0–80 的历史代价。新鲜的移动段沿已确认的通道最多预测 1.6 s，遇断带就停。绕行带代价最高 98。预测不反写历史。定位节点无运动接口；有历史时以 2 Hz 刷新，全过期后恢复原图。保存、显示和净空仍读 `/map`。
- **定位时的过街让行**：仅在定位阶段，将未来 0.8 s 内预测中心线周围 24 cm 的格标为 99。全局规划将 99 视为软代价（致命阈值 100）；局部增加 Nav2 原生 `crossings` 静态层，三值阈值 99，按最大值与 `/map` 静态层合并。旧人流和远期预测不会挡停小车，局部控制器仍检查实际雷达、点云和足迹。见[同图失败与复测](docs/mapping_trials.md#crossing)。
- **避障代价**：自动建图和定位的全局膨胀层用 2.1 m⁻¹ 衰减系数，使局部足迹角点半径处的避障代价介于历史通道和活动行人的峰值之间。局部层及控制器仍用 5.0 m⁻¹。定位时全局与局部的膨胀半径一致，仿真为 36 cm，RDK 为 34 cm。
- **让行与改派**：建图时近人判断用最近 0.9 s 的雷达候选，相机前方近人单独触发暂停。等待过街时可以先补扫同侧可见区域。中转点按到路边、再到观察点的两段距离选择，停车留 36 cm 转身空间。首段出发后，被行人打断的移动目标通常暂缓 8 s；距离超过 2.40 m 的前沿仍可重选，不记作失败。中断环视后只补转余角。

## 每次状态转换要证明什么

- **启动与重绘**：仿真用 ROS 仿真时间。RDK 用系统时间，建图 SLAM 默认 `start_paused: true`，待命 TF 可用不等于地图已建立。重绘按顺序请求地面、融合、可用的 EKF、SLAM 和可用的代价地图服务；超时或失败不得继续启动运动。服务可能已部分生效，界面保留旧图仅用于诊断。重置 SLAM 同时停止待命 TF，新图和新定位都要等有效扫描。
- **定位与制图**：建图时 TF 等待队列为 3。就绪后只排最新一帧，匹配与栅格投射分开执行。TF 按有效扫描源戳 + 0.25 s 发布，栅格保留末关键帧的源戳；断流不续时。[时序与缓存失效条件](src/wheeltec_slam/README.md)
- **导航应答**：仅 RDK 建图将 Humble 行为树 `default_server_timeout` 配为 80 ms。该参数也影响行为树中断时等待取消和结果的时间。跟踪器 TF 容差仍为 0.4 s，不延长目标执行和停滞期限。
- **前沿选点**：距离场、连通性与视线先筛出可用观察点。每簇取净空优先的可见点，用 58.4°、0.62–2.45 m 的观察扇区估算未知面积，遇占据或越界即截断，重复格只算一次。按正常停靠圆面积（π × 0.32² ≈ 0.32 m²）分档，同档保留距离和净空偏好。预计可见至少两个停靠圆的开口优先于小缝；同为大开口时，过街多算两次停靠，另一侧至少高出三档才优先过街。中转的 `gain_m2` 指后续观察点。估算不改地图或通行判定。同侧过街中转点必须能直达，途中不跨别的人流带、墙或未知区，还要让剩余直线距离缩短超过 Nav2 到达容差（16 cm）。已到过的点不再用作常规中转。
- **补扫与等待**：大开口优先于原地凝视；完成一段前沿移动后可顺路看一次，穿越受阻时也可在安全位置观察。被行人打断的凝视进入原有位置冷却，不计成功。同一连通区域内可以有多条独立的接近路线。保留已评分的本侧大开口和最佳跨通道观察点。若首选过街或绕行受阻，先按已有排序检查其他本侧大开口；小缝只在本侧能直达时顺路看。不在同一次决策中改走第二条人流通道。深度目标覆盖率 0.95 是选择补扫任务的参数，不是终态保证。`WAIT` 的 `wait_cause` 区分近处候选行人、绕行路线、穿越通道和临时屏蔽目标；`RECHECK` 只在有疑似残留且有安全观察点时重看。L1–L3 恢复与等待是不同状态。默认不返航。
- **起步进展**：首次平移满 8 cm 前，累计相对出发朝向的最大净转角，每增加 0.08 rad 更新一次进展时间；左右摆回原角度不续期。之后只按位移判断。探索器无进展 8 s、单目标 30 s 与 Nav2 自身的进展检查仍有效。L3 再遇连续快速中止时走原有暂缓逻辑，不反复清全局代价图。
- **阶段一脱困**：雷达高约 16 cm，后方读数不能证明没有 6–10 cm 的低箱。[探索器](src/wheeltec_explore/wheeltec_explore/explorer_node.py)遇阻时只请求清全局代价，不清局部体素；局部滚动地图叠加融合静态层。L2 不再直接请求后退 22 cm，复用开阔方向转向与短移，转完重新查图、雷达与行人。行人出现时取消在途动作；尚未发出的脱困先等待，不跳级。RPP 的路径跟踪仍可倒行。L2 找不到可见落点时不靠水平雷达盲转。L3 对中转点和最终观察点使用同一失败记录，重新选点，不再重复原地旋转，也不把失败点写成墙。[历史反例](docs/HISTORY.md#trials)
- **保存与重载**：`COMPLETED` 要结合 `reason` 和 `saved_prefix` 解释。时间用尽、巡检结束、手动存图、返航成功/受阻均可能结束一轮。内置启动器要求同名四文件非空才允许载入；另核对是否同一轮及是否能冷启动。自定义仅用地图服务器的客户端仍可读 YAML/PGM 对。
- **定位**：切换时 Web 桥停止自己启动的进程组，再启动另一套 launch；不是 AMCL 自动全局重定位。默认按已知起点初始化。两阶段的 RotationShim 在新路径前方 50 cm 的方向偏差超过 0.20 rad 时，先尝试原地对准再交给跟踪器，进入和退出阈值相同。Stage 2 还对齐目标朝向。行为树 2 Hz 重规划、等待让行；不盲退、不盲转。急停锁优先级 255，遥控 100，导航 50。硬件驱动超时补丁依赖实际安装版本。
- **失去依赖**：缺 `twist_mux` 用离线备用仲裁；缺 STVL 时 RDK 转为 `ObstacleLayer`。它不提供同样的体素衰减，不能据此宣称动态清障等效。BPU 缺包或关闭不应阻断压缩预览。仅有 Web 服务不能证明栈、传感器或导航就绪。

## 8080 数据契约

`/api/health` 报告桥进程状态；`/api/preflight` 看 TF、雷达、彩色帧、导航动作接口等。TF 超过 ROS 当前时间 ±1 s 不展示为有效；导航接口可见不代表每个生命周期节点均已激活。`/api/maps` 列出地图，`/api/mode`、`/api/reset_map`、`/api/self_heal` 会改变运行状态。

`/ws` 复用约 10 Hz JSON 遥测、命令和二进制帧。地图为小端 `<BIIIffff`（标识 1、修订号、宽、高、分辨率、原点 x/y/yaw，共 29 字节）后接**整张** PNG，仅在修订号改变时重发；不是按像素增量。`map_ready=false` 使旧图与迟到的旧 PNG 失效。标识 2 后接 JPEG。建图时客户端用 `{"type":"clearance","enabled":true}` 订阅净空层。小端 `<BIff`（标识 3、地图修订号、通行与停靠距离，单位 m）后接透明 PNG。只在底图与两项距离都匹配时绘制；关闭、重置与断线不改变规划参数。

建图时 `/explore/status.nav_started` 是当前平移导航动作发出时的 ROS 秒，取消中或非平移动作为 `null`。点选导航用 `nav.nav_started` 记录目标发送时间。只显示时间戳不早于当前动作的 `/plan`，飞行记录用 `plan_stamp` 标记路径。跟踪器预报碰撞或无法将位姿转换到路径坐标系时，若无运动指令则显示中止原因，下一条新路径不沿用。规划和跟踪请求应答超时另记为 `action_ack_timeout`。超过 0.5 s 未收到 `/cmd_vel` 时，`cmd_vx` 和 `cmd_wz` 为 `null`；数值按两位小数显示。指令不能替代轮速或独立停稳证据。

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
