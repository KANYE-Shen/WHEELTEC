# WHEELTEC v2 Engineering Rules (Brain & Builder Contract)

This repository is maintained under a **clean, high-performance, ROS 2 Humble-native architecture** for the WHEELTEC `mini_4wd` robot running on **D-Robotics RDK X5** (8×ARM Cortex-A55 + 10 TOPS BPU) and verified on **WSL2 Gazebo Fortress 6.18**.

## Non-Negotiable Architecture Rules

1. **Zero Bureaucracy / Zero Over-Defensive Bloat**
   - NEVER add multi-stage paper approval gates, `/proc/<pid>/stat` process inspectors, hardcoded date/trial directories, or custom 50 Hz Python velocity-relay daemons.
   - Reuse standard ROS 2 / Nav2 / vendor packages: `turn_on_wheeltec_robot`, `astra_camera`, `slam_toolbox` (`motion_gated_slam`), `laser_filters`, `nav2_*` (Composable), `twist_mux`, `nav2_collision_monitor`, `spatio_temporal_voxel_layer` (or `nav2_voxel_grid`), `robot_localization`, `auto_relocalization`, and RDK X5 `tros` BPU packages.
   - Keep safety minimal, deterministic, and C++-native: `twist_mux` (`e_stop > teleop > nav2`) → `nav2_collision_monitor` → `wheeltec_robot_node` (0.3s serial expiry patch).

2. **Performance First (Target: >300% Speedup on ARM Cortex-A55)**
   - **NEVER** iterate cell-by-cell over `OccupancyGrid.data` or `Image` pixels in pure Python loops (`for y in ... for x in ...`, `tuple(grid.data)`, tuple-set inflation). Use **C++** or vectorized **NumPy + OpenCV (`cv2.distanceTransform`, `cv2.connectedComponents`)** releasing the GIL.
   - **NEVER** query DDS graph discovery (`get_publishers_info_by_topic`, `service_is_ready`) inside high-frequency timer callbacks.
   - **NEVER** serialize full maps as JSON repeatedly; send revision-gated compressed binary payloads over persistent WebSocket.
   - Use ROS 2 Composable Containers (`use_intra_process_comms: true`) for C++ perception/Nav2 pipelines and `always_send_full_costmap: false`.

3. **Exact Hardware Fidelity (Verified via SSH in `docs/robot_inventory.md`)**
   - Chassis (`mini_4wd` rubber 4WD skid-steer, in-place rotation allowed, `vy = 0`):
     - Rectangular footprint: `[[-0.150, -0.118], [-0.150, 0.119], [0.146, 0.119], [0.146, -0.118]]` (29.6 × 23.7 cm, circumscribed radius 0.191 m).
     - Frames: `map` → `odom_combined` → `base_footprint` → `base_link` (`z=+0.0682`) → `laser` (`+0.03163, +0.00009, +0.09292`), `camera_link` (`+0.10709, +0.00032, +0.07670`).
   - 2D LiDAR (`ls_N10Plus_uart`): 10 Hz, 540 beams, 360° with masked blind sector `[150°, 180°]` (30°).
   - Depth Camera (`Orbbec Astra Pro`, USB `2bc5:0403` + `2bc5:0501`): `320×240 @ 15 Hz` (`16UC1` mm), HFOV `58.4°`, VFOV `45.5°`, **near blind zone `< 0.60 m`**, reliable range `[0.60 m, 3.00 m]`. **NEVER** clear costmap/STVL voxels inside `< 0.65 m` using depth rays.
   - IMU: STM32 onboard IMU (`/imu/data_raw`) MUST dominate yaw/yaw-rate in EKF (`30 Hz`) to reject 4WD rubber tire rotation slip.

4. **Sim-to-Real Contract Parity**
   - Every ROS 2 node in `src/wheeltec_fusion`, `src/wheeltec_explore`, and `web/` MUST use the exact same topic names, message types, and TF frames in WSL2 Gazebo Fortress (`use_sim_time:=true`) and on RDK X5 (`use_sim_time:=false`).
   - WSL2 Gazebo Fortress MUST use `--render-engine ogre` (Ogre1); Ogre2 crashes under WSLg.

5. **Work Order Discipline**
   - Follow the active file in `docs/work_orders/` strictly. Do not invent extra abstractions, do not weaken acceptance tests, and keep diffs clean and well-tested.
