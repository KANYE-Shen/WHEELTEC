# WHEELTEC v2 Architecture & Interface Contract

## 1. System Overview

Two-stage autonomous mobile robot system for **WHEELTEC `mini_4wd` + D-Robotics RDK X5 + `ls_N10Plus` 2D LiDAR + Orbbec Astra Pro RGB-D** designed for **cluttered, dynamic indoor labs** (thin chair/tripod legs, low floor lab equipment `< 15 cm`, narrow passages, walking humans):

- **Stage 1 (Full Autonomous Mapping & Multi-Modal Refinement)**:
  - Autonomous ESDF frontier exploration (`< 15 ms`/cycle) + targeted Astra Pro active gaze / arc parallax verification.
  - Real-time dynamic human masking (BPU `yolov8-seg`/`mono2d_body_detection` on RDK X5; identical contract emulator in Gazebo) keeps humans **out of the static 2D map** while keeping them **inside the real-time STVL local obstacle layer** for safe yielding.
  - Dual-layer fusion: clean static LiDAR drives `motion_gated_slam` (`slam_toolbox`) pose graph; `wheeltec_fusion` attaches compact Astra depth-obstacle keyframes (vertical chair-leg columns + RANSAC ground-rejected low floor equipment) to pose-graph nodes for loop-closed asymmetric 2D map fusion (preventing LiDAR rays from erasing thin chair legs while removing LiDAR speckles).
- **Stage 2 (One-Click Localization & Web Click-to-Navigate)**:
  - Lifecycle mode switch loads the Astra-fused 2D map + `.posegraph` (`slam_toolbox` localization or AMCL + `auto_relocalization`).
  - Browser Web UI streams revision-gated binary maps over a single WebSocket; click/drag sets Nav2 `NavigateToPose` goals with live global path and dynamic obstacle visualization.

## 2. Standard ROS 2 Topic & TF Contract (Sim == Real Robot)

| Interface | Name | Type | Notes |
| --- | --- | --- | --- |
| TF Tree | `map` → `odom_combined` → `base_footprint` → `base_link` → `{laser, camera_link, camera_depth_optical_frame, gyro_link}` | `tf2_msgs/TFMessage` | Identical frame names in Sim & RDK X5 |
| Raw LiDAR | `/scan` | `sensor_msgs/LaserScan` | 10 Hz, 540 beams, 150–180° masked, `frame_id: laser` |
| Static Filtered LiDAR | `/scan_static` | `sensor_msgs/LaserScan` | Speckle/shadow filtered + dynamic human sectors masked → feeds `slam_toolbox` |
| Astra Depth | `/camera/depth/image_raw` | `sensor_msgs/Image` (`16UC1`, mm) | `320×240 @ 15 Hz`, `0` inside `< 0.60 m` blind zone |
| Astra Depth Info | `/camera/depth/camera_info` | `sensor_msgs/CameraInfo` | HFOV `58.4°`, VFOV `45.5°` |
| Astra Color | `/camera/color/image_raw` | `sensor_msgs/Image` (`rgb8`/`bgr8`) | `640×480 @ 15 Hz` (MJPEG on real car) |
| Wheel Odom | `/odom` | `nav_msgs/Odometry` | Raw chassis odometry (with skid-steer slip in sim) |
| IMU | `/imu/data_raw` | `sensor_msgs/Imu` | Onboard STM32 IMU, dominates EKF yaw/yaw_vel |
| Filtered Odom | `/odom_combined` | `nav_msgs/Odometry` | Output of `robot_localization` EKF at 30 Hz |
| Dynamic Person Mask | `/perception/person_boxes` | `std_msgs/String` (JSON) or `vision_msgs/Detection2DArray` | Standard contract: `{"stamp": float, "frame_id": "camera_depth_optical_frame", "boxes": [{"u1":int,"v1":int,"u2":int,"v2":int,"score":float,"depth_m":float}]}` |
| Astra 3D Obstacle Cloud | `/fusion/obstacle_points` | `sensor_msgs/PointCloud2` | Compact ground-rejected static+dynamic obstacles → feeds Nav2 STVL/VoxelLayer |
| Static Depth Summary | `/fusion/static_points` | `sensor_msgs/PointCloud2` | Human-masked static chair legs + low floor equipment → feeds `posegraph_map_fuser` |
| Raw SLAM Map | `/map_slam` | `nav_msgs/OccupancyGrid` | Output of `motion_gated_slam` |
| Fused 2D Map | `/map` | `nav_msgs/OccupancyGrid` | Loop-closed asymmetric LiDAR + Astra fused map (used by explorer, Nav2 global costmap, Web UI, map_saver) |
| Velocity Input | `/cmd_vel_nav`, `/cmd_vel_teleop` → `/cmd_vel_mux` → `/cmd_vel` | `geometry_msgs/Twist` | `twist_mux` → `nav2_collision_monitor` → base driver |

> Note: Using a compact JSON `std_msgs/String` on `/perception/person_boxes` avoids requiring `vision_msgs` to be installed on both RDK X5 and WSL2 while staying 100% typed, self-describing, and <500 bytes/msg!

## 3. Repository Layout

```text
WHEELTEC/
├── README.md                  # Quickstart & workflow
├── ARCHITECTURE.md            # System architecture & ROS 2 contract
├── AGENTS.md                  # Engineering rules for agents
├── docs/
│   ├── robot_inventory.md     # Verified RDK X5 hardware, USB, URDF & TROS dossier
│   └── work_orders/           # Atomic specs (M1..M5) for Builder execution
├── src/
│   ├── wheeltec_slam/         # C++ motion_gated_slam (stationary keyframe dedup)
│   ├── wheeltec_fusion/       # C++ Composable: dynamic masking, Astra leg/clutter filter, PoseGraph map fuser
│   └── wheeltec_explore/      # Vectorized ESDF autonomous explorer + Astra active gaze
├── sim/
│   ├── models/mini_4wd_sim/   # 1:1 mini_4wd + ls_N10Plus + Astra Pro + IMU SDF
│   ├── worlds/                # Tier 1..4 extreme lab Gazebo Fortress worlds
│   ├── config/                # Sim bridge, EKF, SLAM, Nav2 configs
│   ├── launch/                # Unified Gazebo + stack launch
│   └── eval/                  # Automated headless Tier 1..4 scoring & regression suite
├── robot/
│   ├── config/                # RDK X5 EKF, SLAM, Nav2, twist_mux, collision_monitor, BPU configs
│   ├── launch/                # RDK X5 Composable 3-container bringup (Stage 1 & Stage 2)
│   ├── driver/                # STM32 0.3s command-expiry patch
│   └── systemd/               # Minimal board service units
└── web/
    ├── backend/               # Lightweight FastAPI + single WebSocket binary delta bridge
    └── frontend/              # React + Canvas2D Stage 1 auto-map & Stage 2 click-to-nav UI
```

## 4. Progressive 4-Tier Gazebo Acceptance Gate

Real-robot deployment (M5) is gated on passing all 4 headless simulation tiers in WSL2 Gazebo Fortress:
- **Tier 1 (`tier1_thin_legs`)**: 6×6 m room with 6 thin-legged chairs (2–3 cm legs), tripods, overhanging tables → chair-leg recall ≥ 90%, 0 collisions, frontier planning < 20 ms, active Astra gaze verified.
- **Tier 2 (`tier2_floor_clutter`)**: Tier 1 + 10+ low floor lab items (5–14 cm height, below 16.1 cm LiDAR plane!) + 50 cm narrow aisles → 100% floor-item obstacle detection, 0 crush/collisions, wall p95 ≤ 8 cm.
- **Tier 3 (`tier3_dynamic_humans`)**: Tier 2 + 2–3 animated walking `<actor>` humans crossing front/side/rear → 0 human collisions, static map ghost ratio < 0.5%.
- **Tier 4 (`tier4_extreme_lab`)**: 8×8 m full chaos (Tier 1–3 + sensor dropouts + 1.5° camera pitch perturbation + 4WD skid noise) → Stage 1 auto-explore → auto-save → Stage 2 relocalize + 5-point click navigation (< 15 cm goal error, 0 collisions).
