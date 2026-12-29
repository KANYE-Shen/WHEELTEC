# 转弯重影：先查同一时刻的激光、里程计和深度

**保留 IMU 主导的转向估计，不给平移加固定折扣。** 两段仿真共 113 个转向时间窗。固定平移时，每一窗用原轮速与 IMU 融合出的偏航角对齐激光，都比用轮式里程计的偏航角速度积分更准。把平移改为 90% 或 110% 都使整体残差变大。两段旧记录都没有 RGB，无法评估[现已可选的视觉融合](#vision)或推断实验室地板的滑移率。

[实车](../robot/config/ekf_rdk.yaml)和[仿真](../sim/config/ekf_sim.yaml)默认都用 30 Hz 平面 EKF：只融合 `/odom` 的 vx、vy，偏航和偏航角速度由 IMU 提供。仿真直接读 `/imu/data_raw`。[仿真适配器](../sim/scripts/sim_sensor_adapter.py)在轮式里程计的偏航角速度绝对值超过 0.05 rad/s 时额外注入转向误差，未对平移注入同样的比例误差。

**RDK 停车时怎样防止航向慢慢转走？** [停车校正](../src/wheeltec_fusion/src/stationary_imu.hpp)只作用于 EKF 的 `/imu/stationary_corrected`，诊断仍可读原始 IMU。每包用一次新轮速：轮速源戳须在 IMU 之前 0–30 ms，接收反序时最多等 15 ms。轮速 vx、vy、wz 都为零且陀螺仪 |wz| < 0.008 rad/s 持续 0.5 s，才保持偏航并将送去融合的 wz 置零。起步保留已扣除的偏移，按实际 IMU 增量继续转向，避免跳回漂移后的角度。原戳、横滚与俯仰保留。

没有配对、测量乱序或 IMU 中断超过 150 ms 时重新判断静止。车轮不转、外力又让车极慢地转动时，仅靠这两路传感器难以与漂移区分。[本次停车回放](mapping_trials.md#tf-freshness)没有覆盖实车冷热机和动态转向。

## 车转得不够，和定位没跟上，是两种问题

另取 32 份有最终速度指令和世界轨迹的三、四档仿真记录，比较实际运动与 `/cmd_vel`。在指令已稳定约 0.3 s、转速绝对值至少 0.20 rad/s 时，用不重叠的约 100 ms 窗口估计车身转速。下表的 P50 是逐窗比值的中位数，窗口不是独立试验。

| 运动 | 连续段 / 窗口 | 实际角速 ÷ 指令 P10 / P50 / P90 | 实际前进速度 ÷ 指令 P50 |
|---|---:|---|---:|
| 前进转弯 | 188 / 1,765 | 0.525 / **0.656** / 0.803 | 0.998 |
| 原地旋转 | 73 / 1,128 | 0.518 / **0.551** / 0.642 | — |

`replay3` 的 107.68–108.28 s，最终指令 −0.6365 rad/s，IMU −0.3558 rad/s，世界轨迹 −0.3559 rad/s。IMU 看到了真实的欠转。另一轮 `laserCurb` 在 79.3–79.8 s 指令 −0.50 rad/s，轨迹只有 −0.268 rad/s。两个右转末段 200 ms 仍分别只达到指令的 59% 和 52%，不能全归因于起步延迟。两次紧接着都出现了前角压住已知障碍格的情况，见[回放](mapping_trials.md#tracking)。

同为 0.14–0.20 m/s、转速指令绝对值 0.50 rad/s 的前进窗口，车头与最近世界坐标轴夹角从 0–10° 变为 40–45° 时，角速比中位数从 0.794 变为 0.534。这种仿真方向依赖性不支持统一放大角速度。倒退只有切换中的四个完整转弯窗，不足以估计稳态表现。

## 同一段数据，只换一个变量

在 WSL2、Humble、i7-14700HX 上用 [slip.py](../sim/eval/slip.py) 只读两段已有的二档地杂仿真 bag，均读到文件结束。它们录于本次集成前；评估基于 `main@495a7b2`，EKF 配置及适配器与原基线 `53a0406` 一致。二档 [M3 启动设置](../sim/eval/verify_explore_m3.py)：出生点 (−2, 0) m，默认种子 0，滑移系数 1，支架俯仰误差 +1.5°，无额外丢束。两行各自做对照，不作版本间比较。

| 数据 | 可用窗 / 候选窗 | 转向窗 | 转向：轮式里程计 / EKF（mm） | 平移窗 | 平移：0.9 / 1.0 / 1.1 倍（mm） |
| --- | ---: | ---: | ---: | ---: | ---: |
| `t2frames` | 41 / 41 | 31 | 284.52 / **20.70** | 15 | 24.50 / **18.97** / 25.04 |
| `candidate2_motion` | 106 / 107 | 82 | 281.77 / **21.39** | 30 | 23.06 / **19.10** / 23.90 |

- 10 Hz 的 `/scan_static` 每隔十帧取一对，窗长 1 ± 0.05 s。按消息头时刻插值 `odom_combined → base_footprint` 及轮式里程计、陀螺仪各自积分出的偏航角。不外推，不跨越超过 100 ms 的缺口。第二段首帧早于里程计。第一段仿真模型位姿的源时间戳全为 0，因此不作为同步真值。
- 雷达点按[安装偏移](robot_inventory.md)变到车体坐标，用候选相对运动把末帧投到首帧。表中为每窗最近激光端点距离中位数，再跨窗取中位数，越小越好。未拟合两帧，所以配准器不会替错误运动消掉残差。遮挡、激光角分辨率、动态物体和实车扫描畸变也能改变这个数，它不等于位姿误差。
- 转向窗要求陀螺积分绝对值 ≥0.2 rad，平移窗要求 EKF 净位移 ≥0.10 m，两组可重叠。转向只替换偏航，平移只缩放位移向量。两段各有 2/15、6/30 个平移窗中别的尺度更优；检查 CSV 里的具体时刻，不把局部差异推广成全程轮径修正。

## 深度与激光需要按采集时刻对齐

`t2frames` 的 652 张深度图中有 427 张可比较。取最近的静态激光（相差 ≤50 ms），时间差中位数 24 ms、P95 为 48 ms。固定二档已知俯仰 +1.5°，按相机内参反投影 0.60–2.80 m 的深度，仅取激光平面上下 5.5 mm 内至少 20 个点的帧。把两帧当同时采集，帧内最近端点距离中位数的 P50 / P95 为 **18.14 / 38.72 mm**；按两帧各自的 EKF 位姿补偿后为 **16.28 / 24.08 mm**。两种计算用完全相同的像素和配对。深度帧可共享一次激光扫描。

这验证了时间补偿的价值。[融合器](../src/wheeltec_fusion/src/map_fuser.cpp)已按各采集时刻查里程计，把静态深度关键帧锚定到激光位姿图；这里的对照没有重跑建图。实车若仍重影，先分开看 `/map_slam` 和 `/map`，核对 TF 覆盖、外参及 `/fusion/ground_pitch_deg`。不要把仿真的 +1.5° 写到车上。

## 复查

在仓库根目录运行，路径换成已有的 SQLite3 bag 目录。输入为单段连续、源时间递增的 `/scan_static`、`/tf`、`/odom`、`/imu/data_raw`。可选深度检查还需 `/camera/depth/image_raw`（16UC1 毫米）、固定内参的 `/camera/depth/camera_info` 和已知向下俯仰角；假定其余外参为 mini_4wd 标称值。

```bash
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=105
python3 -m pytest -q sim/eval/test_slip.py
python3 sim/eval/slip.py /path/to/t2frames --pitch-deg 1.5 --csv /tmp/t2.csv
python3 sim/eval/slip.py /path/to/candidate2_motion --csv /tmp/motion.csv
```

<a id="vision"></a>
## 开启视觉后，什么会改变？

用[仿真主栈开启视觉](DEVELOPER_WORKFLOW.md#visual-slam)后，视觉速度参与导航里程计，视觉回环只修正 RTAB-Map 自己的位姿图。

- **RGB-D 视觉里程计（VO）**：[视觉节点](../robot/launch/visual_slam.launch.py)用配准的彩色图、深度和彩色相机内参估计平面运动，输出 `/vision/vo`。跟踪丢失时不发布空里程计。
- **松耦合视觉惯性里程计（VIO，含轮速）**：唯一的 `robot_localization` EKF 增加 `odom1=/vision/vo`，只融合其 vx、vy，不融合视觉绝对位姿或转角。轮速与 IMU 输入保留，输出仍是 `/odom_combined`。
- **视觉回环与 RGB-D SLAM**：RTAB-Map 按时间查 `odom_combined → base_footprint`，结合 RGB-D 和 `/scan_static` 建图。独立栅格 `/vision/map` 使用 `vision_map` 坐标系。两个视觉节点都不发布 TF，回环不改写导航的 `map → odom_combined`，也不覆盖 `/map` 或已保存的原图。

**实车在标定核验前保持关闭。** Fortress 同源 RGB-D 已对齐；Astra 的 640×480 彩色和 320×240 深度要先分别校正，再按光学帧 TF 将深度投到彩色图，保留原深度时间戳。核对两路标定来源、光学外参、配准边缘和连续帧时差（近似同步上限 35 ms）。[行人桥](../robot/scripts/bpu_person_bridge.py)的检测框缩放不能替代配准。评估增益时在同一路段比较开关两组的激光残差、独立位移误差、跟踪丢失率和计算开销。

[四档全程结果](mapping_trials.md#m4-run)中，视觉速度进入主 EKF 的订阅链，RTAB-Map 报告了一次视觉回环。Astra 分支另在隔离的空 ROS 域检查了校正、配准和两个消费者的实际话题连接，彩色、深度各有独立的校正与压缩话题。该检查没有相机输入。

## 选型依据

2026-12-27 查 GitHub，以下仓库均未归档；日期为仓库最近推送，并非 Humble 发布日。

| 项目 | 与本问题相关的取舍 |
| --- | --- |
| [robot_localization](https://github.com/cra-ros-pkg/robot_localization/blob/humble-devel/package.xml) · Apache-2.0 · 11-02 | 现有 ROS 2、Eigen、TF2 链。[配置指南](https://github.com/cra-ros-pkg/robot_localization/blob/humble-devel/doc/configuring_robot_localization.rst)提醒避免重复融合编码器信息；[Humble 跳变报告](https://github.com/cra-ros-pkg/robot_localization/issues/950)提示应检查动态 TF，而非只看静止定位。 |
| [evo](https://github.com/MichaelGrupp/evo) · GPL-3.0 · 12-17 | 相对位姿误差评估依赖可对应的轨迹、NumPy 和 rosbags。[重复配对问题](https://github.com/MichaelGrupp/evo/issues/804)说明放宽最近时间匹配的风险。这里直接用 Humble 读包，对连续运动插值。 |
| [Open3D](https://github.com/isl-org/Open3D/blob/main/cpp/open3d/geometry/PointCloud.cpp) · MIT · 12-20 | 点云最近邻距离用 KD 树和 TBB；[距离方向问题](https://github.com/isl-org/Open3D/issues/5066)区分欧氏距离与沿法线距离。二维端点只需项目已有的 SciPy cKDTree。 |
| [RTAB-Map ROS](https://github.com/introlab/rtabmap_ros/tree/ros2/rtabmap_odom) · BSD-3-Clause · 12-05 | 可选视觉分支使用 RGB-D 里程计与图优化。遇到[话题有数据但未同步](https://github.com/introlab/rtabmap_ros/issues/829)，先查图像、内参和雷达时间戳及 TF 覆盖。 |
| [image_pipeline](https://github.com/ros-perception/image_pipeline/tree/humble/depth_image_proc) · BSD | 使用 Humble 3.0.9 的 `image_proc` 和 `depth_image_proc`，依赖 OpenCV、TF2、image_geometry 和 image_transport。[配准实现](https://github.com/ros-perception/image_pipeline/blob/humble/depth_image_proc/src/register.cpp)使用两路相机模型和光学变换；排障时分别核对 [QoS](https://github.com/ros-perception/image_pipeline/issues/1044) 和时间戳。 |
