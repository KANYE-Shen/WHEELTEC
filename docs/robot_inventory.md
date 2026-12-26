# WHEELTEC RDK X5 实车硬件、目录树与可复用资产档案

> 采集方式：通过本机私钥只读 SSH 连接 `wheeltec@192.168.0.100`，全程零控制指令、零进程启停、零文件修改。本档案作为仿真建模（Sim-to-Real 对齐）与实车部署的硬件事实基准。

## 1. 算力平台与系统状态

- **主板**：D-Robotics RDK X5 V1.0 (`aarch64`) — 8×ARM Cortex-A55 @ 1.5 GHz + **10 TOPS BPU** + 硬件 VPU (`hobot_codec`)
- **系统**：Ubuntu 22.04.5 LTS / Linux 6.1.83 PREEMPT / ROS 2 Humble + **TROS Humble 2.3.3** (`/opt/tros/humble`)
- **内存/磁盘**：7,080 MiB（可用 ~6.3 GiB）/ 57G 根分区（剩 12G，已用 80% → 录包需上限 ≤ 500 MB）
- **DDS**：已装 `rmw_fastrtps_cpp` 与 `rmw_cyclonedds_cpp`

## 2. 双摄像头精确区分与 USB 拓扑

| 外设 | USB VID:PID & Bus/Dev | 驱动 / 节点 | udev 软链 | 定位 |
| --- | --- | --- | --- | --- |
| 普通 RGB 相机 | `0bda:3031` (`Bus 001 Dev 003`, Realtek Integrated Webcam) | `uvcvideo` → `/dev/video0`, `/dev/video1` | `/dev/RgbCam` | 备用 2D 相机（默认待机省 USB 2.0 带宽） |
| **Astra Pro 深度/IR** | `2bc5:0403` (`Bus 001 Dev 008`, Orbbec Astra Pro) | OpenNI2 (`astra_camera_node`) | `/dev/astra_pro` | 核心深度流（`<0.60 m` 盲区，HFOV `58.4°`，VFOV `45.5°`） |
| **Astra Pro 自带 RGB** | `2bc5:0501` (`Bus 001 Dev 006`, Orbbec Astra Pro HD Camera) | `uvcvideo` → `/dev/video2`, `/dev/video3` | `/dev/astrauvc`, `/dev/Astra_Pro` | 与深度刚性对齐的彩色流（喂给 BPU 检测行人） |
| 2D LiDAR (`ls_N10Plus`) | `1a86:55d4` (`Bus 001 Dev 005/007`) | `cdc_acm` → `/dev/ttyACM0` | `/dev/wheeltec_lidar` | 10 Hz, 540 束, 360°（配置屏蔽 `150°–180°` 30° 后盲区） |
| STM32 底盘 (+板载 IMU) | `1a86:55d4` (`Bus 001 Dev 005/007`) | `cdc_acm` → `/dev/ttyACM1` | `/dev/wheeltec_controller` | `mini_4wd` 四驱滑移 + `/odom` + `/imu/data_raw` |

**USB 2.0 带宽与版本差异**：采集时 5 个外设共用 Bus 001（480M Hub），Bus 002（USB 3.1 5G）空置。原建议的 15 Hz 仍用于仿真；`7438c35` 针对板上 UVC 模式改为[请求深度 320×240、彩色 640×480 MJPEG，均 30 Hz](../robot/launch/robot_stack.launch.py)，关闭 IR 与原生点云。请求值不等于实测值。复查设备链接、实际协商格式、两路独立帧率、时间戳和丢帧，不能用网页显示帧率推算传感器吞吐。

## 3. 真实物理尺寸与 TF 外参（来自 `mini_4wd_robot.urdf` / `robot_model.yaml` / `param_mini_4wd.yaml`）

- **真实矩形足迹**：`[[-0.150, -0.118], [-0.150, 0.119], [0.146, 0.119], [0.146, -0.118]]`（长 29.6 cm × 宽 23.7 cm，外接半径 0.191 m）
- **四轮布局**：轴距 17.2 cm（前 `+0.079` / 后 `-0.093`），轮距 18.2 cm（`±0.091`），轮心相对 `base_link` `z = -0.0363`
- **TF 外参**：
  - `base_footprint → base_link`: `(0.0, 0.0, 0.0682)`
  - `base_link → laser`: `(+0.03163, +0.00009, +0.09292)`（**离地 16.1 cm**）
  - `base_link → camera_link`: `(+0.10709, +0.00032, +0.07670)`（**前伸 10.7 cm，离地 14.5 cm**）
  - `base_link → gyro_link`: `(0, 0, 0)`

## 4. 车端预装可复用 ROS 2 / TROS BPU 资产

- **BPU 模型 (`~/config/` & `/opt/tros/humble`)**：`yolov8segworkconfig.json`、`yolov8workconfig.json`、`multitask_body_head_face_hand_kps_960x544.hbm`、`tros-humble-mono2d-body-detection`、`tros-humble-hobot-mot`、`tros-humble-hobot-codec`、`tros-humble-hobot-shm`
- **厂商包 (`~/wheeltec_ros2/src/`)**：`turn_on_wheeltec_robot`、`ros2_astra_camera-master`、`wheeltec_robot_nav2`（原生支持 `use_composition:=True`）、`wheeltec_robot_slam`、`wheeltec_robot_urdf`、`auto_relocalization`（向量化距离场 1–3s 全局重定位）、`laser_filters`、`robot_localization`、`lslidar_driver`
- **采集时的 APT 候选包（ARM64 `mirrors.ustc.edu.cn`）**：`ros-humble-twist-mux`、`ros-humble-spatio-temporal-voxel-layer`、`ros-humble-pointcloud-to-laserscan`
