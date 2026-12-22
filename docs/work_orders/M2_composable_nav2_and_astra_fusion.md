# Work Order M2: Composable Nav2 Base (`twist_mux` + `STVL`) & C++ Astra Static/Dynamic Map Fusion (`wheeltec_fusion`)

**Owner**: Builder (GPT 6.3 Astra via Codex)  
**Reviewer / Gatekeeper**: Architect (Antigravity)  
**Branch**: `refactor/v2-clean`  
**Repo Root (Windows)**: `D:\虚拟c盘\WHEELTEC` (WSL2 path: `/mnt/d/虚拟c盘/WHEELTEC`)  
**WSL2 Build Workspace**: `/home/wheeltec/wheeltec_sim_ws` (build packages via `colcon build --base-paths /mnt/d/虚拟c盘/WHEELTEC/src --symlink-install`)

---

## Objective

Implement the high-performance **C++ Composable Perception & Fusion package (`src/wheeltec_fusion`)** and the **Zero-Copy Composable Nav2 + `twist_mux` + `collision_monitor` stack** that:
1. Solves **thin chair/tripod legs** (vertical column feature + asymmetric anti-erasure in persistent 2D map);
2. Solves **low floor lab equipment (< 15 cm)** even under an **uncalibrated 1.5° camera pitch bump** (online RANSAC ground-plane self-calibration + blob filtering + STVL 0.65 m blind-zone memory);
3. Solves **walking humans** ("keep out of static `/map`, keep inside real-time local STVL & `collision_monitor` for safe yielding!");
4. Unlocks **50 cm narrow lab aisles** using the real `mini_4wd` rectangular footprint (`29.6 × 23.7 cm`) instead of legacy 0.48 m radius;
5. Eliminates legacy 5-hop Python control latency and achieves `< 5 ms/frame` perception + `< 10 ms/update` map fusion.

---

## Pre-Check Before Writing Code

1. Add `camera_pitch_error_deg` (default `0.0`) to `sim/launch/sim_world.launch.py` and `sim/scripts/sim_sensor_adapter.py`:
   - Physical Gazebo sensor pitch = `camera_pitch_deg + camera_pitch_error_deg`.
   - Published static TF (`base_link → camera_link`) pitch = `camera_pitch_deg` ONLY (so `camera_pitch_error_deg:=1.5` simulates a real-world **uncalibrated** 1.5° camera bracket bump!).
   - `project_person` inside `sim_sensor_adapter.py` uses the physical pitch (`camera_pitch_deg + camera_pitch_error_deg`).
   - Keep existing `verify_sim_m1.py` 100% passing (when `camera_pitch_error_deg:=0.0`).

---

## Exact Deliverables

### 1. C++ Package `src/wheeltec_fusion/` (`ament_cmake`, C++17, `rclcpp_components`)
Build with `-O3` optimization. All three nodes MUST be registered via `RCLCPP_COMPONENTS_REGISTER_NODE` so they run zero-copy inside a single `component_container_mt` (and also have standalone executables or composable loading).

#### Node A: `wheeltec_fusion::DynamicMaskNode`
- **Subscriptions**:
  - `/scan` (`sensor_msgs/msg/LaserScan`, `SensorDataQoS`)
  - `/camera/depth/image_raw` (`sensor_msgs/msg/Image`, `16UC1`, `SensorDataQoS`)
  - `/camera/depth/camera_info` (`sensor_msgs/msg/CameraInfo`, `SensorDataQoS`)
  - `/perception/person_boxes` (`std_msgs/msg/String`, JSON per `ARCHITECTURE.md`)
- **Parameters**:
  - `box_max_age_s: 0.35`, `box_pad_px: 10`, `depth_margin_near_m: 0.55`, `depth_margin_far_m: 0.75`
  - `lidar_angle_pad_rad: 0.06`, `speckle_max_jump_m: 0.22`, `shadow_min_angle_deg: 7.0`
- **Behavior**:
  1. **Output `/scan_static` (`sensor_msgs/msg/LaserScan`)**:
     - Fast single-pass C++ **Speckle + Grazing-Shadow filter** on `/scan` (removes isolated 1-beam spikes where both neighbors jump `> speckle_max_jump_m`, and grazing mixed-pixel artifacts at thin edges).
     - For each fresh person box `[u1, v1, u2, v2, depth_m]`: projects padded horizontal bounds `[u1 - pad, u2 + pad]` through camera `fx, cx` and static TF `laser ← camera_depth_optical_frame` to laser angular sector `[theta_min - pad, theta_max + pad]`. Masks beams in that sector whose range falls in `[depth_m - depth_margin_near_m, depth_m + depth_margin_far_m]` to `NaN`.
     - **CRITICAL**: Never modify raw `/scan` (Nav2 local costmap & `collision_monitor` MUST still see raw `/scan` for human collision avoidance!).
  2. **Output `/camera/depth/image_static` (`sensor_msgs/msg/Image`, `16UC1`)**:
     - Copies depth frame and zeroes pixels inside padded fresh person boxes whose depth (in m) falls inside `[depth_m - depth_margin_near_m, depth_m + depth_margin_far_m]`. Preserves background walls and non-human floor clutter.

#### Node B: `wheeltec_fusion::AstraObstacleFilterNode`
- **Subscriptions**:
  - `/camera/depth/image_raw` (`16UC1`, for real-time obstacle cloud WITH humans!)
  - `/camera/depth/image_static` (`16UC1`, for static map fusion WITHOUT humans!)
  - `/camera/depth/camera_info`
  - Static TF `base_footprint ← camera_depth_optical_frame`
- **Parameters**:
  - `min_depth_m: 0.60`, `max_depth_m: 2.80` (strictly respects Astra Pro 0.60 m blind zone & quadratic noise envelope!)
  - `min_obstacle_height_m: 0.038`, `max_obstacle_height_m: 0.60`
  - `leg_min_span_m: 0.10`, `leg_max_depth_spread_m: 0.06`
  - `clutter_max_height_m: 0.25`, `clutter_min_blob_px: 6`
  - `voxel_leaf_m: 0.03`, `enable_ransac_ground: true`, `max_tilt_correction_deg: 5.0`
- **Behavior (2D Depth-Space Processing, target `< 3 ms/frame`)**:
  1. **Online RANSAC Ground-Plane Self-Calibration**:
     - Periodically (on startup and every ~30 frames), samples valid pixels in the lower half of the depth image whose nominal TF-transformed `z` lies in `[-0.12 m, +0.12 m]`.
     - Runs fast 3-point RANSAC (e.g. 40 iterations on subsampled candidates, `< 0.4 ms`) to fit plane `n · p + d = 0` in `base_footprint`.
     - Accepts the fitted plane if inlier ratio `>= 0.35`, `|tilt| <= max_tilt_correction_deg`, and `|d| <= 0.05 m`; smooths with EMA (`alpha = 0.25`) to prevent jitter.
     - Computes height above calibrated ground `h(p) = n · p + d` for every pixel in `[min_depth_m, max_depth_m]`.
  2. **Dual-Channel Feature Extraction**:
     - **Channel 1 (Thin Chair / Tripod Legs)**: Scan each column (stride 1 or 2): group valid pixels with `h in [min_obstacle_height_m, max_obstacle_height_m]` that have consistent depth (`|d - d_run| <= leg_max_depth_spread_m`); keep runs whose vertical span `h_max - h_min >= leg_min_span_m`.
     - **Channel 2 (Low Floor Lab Equipment)**: Binary mask of valid pixels with `h in [min_obstacle_height_m, clutter_max_height_m]`; run `cv::connectedComponentsWithStats` (or fast morphological opening + area filter) keeping connected components with area `>= clutter_min_blob_px`.
     - Union of Channel 1 and Channel 2 forms the filtered obstacle mask.
  3. **Voxel Downsample & Publish (`frame_id: base_footprint`)**:
     - Run the exact same fast pipeline on `/camera/depth/image_raw` → publish **`/fusion/obstacle_points`** (`sensor_msgs/msg/PointCloud2`, includes humans + legs + floor equipment, feeds Nav2 STVL).
     - Run on `/camera/depth/image_static` → publish **`/fusion/static_points`** (`sensor_msgs/msg/PointCloud2`, excludes humans, feeds `PoseGraphMapFuserNode`).
     - Log/expose rolling average processing time (`ms`) on a lightweight diagnostic topic or parameter/log every 5 s.

#### Node C: `wheeltec_fusion::PoseGraphMapFuserNode`
- **Subscriptions**:
  - `/map_slam` (`nav_msgs/msg/OccupancyGrid`, Transient Local, from `motion_gated_slam`)
  - `/fusion/static_points` (`sensor_msgs/msg/PointCloud2`)
  - `/scan_static` (`sensor_msgs/msg/LaserScan`)
  - `/slam_toolbox/graph_visualization` (`visualization_msgs/msg/MarkerArray`, optional loop-closure node positions)
  - TF `map → odom_combined → base_footprint`
- **Publications**:
  - `/map` (`nav_msgs/msg/OccupancyGrid`, Transient Local, Reliable) — the clean, fused, loop-closed 2D navigation map!
- **Parameters**:
  - `keyframe_min_dist_m: 0.10`, `keyframe_min_yaw_rad: 0.12`, `keyframe_max_interval_s: 1.0`, `max_keyframes: 600`
  - `depth_confirm_hits: 2` (require >=2 static depth observations before promoting a cell to protected occupied)
  - `dynamic_clear_passes: 4` (require >=4 subsequent free-ray pass-throughs to carve an unprotected dynamic LiDAR ghost)
  - `max_fuse_range_m: 2.60`, `min_fuse_range_m: 0.62`
- **Behavior (target `< 8 ms/update`)**:
  1. **Compact Keyframe Storage (Loop-Closure Safe)**:
     - On motion threshold or timer, stores a `DepthKeyframe`:
       - `stamp`, `pose_odom` (`odom_combined → base_footprint`), `pose_map` (`map → base_footprint`), and quantized 2D `(x, y)` static obstacle points in `base_footprint` (from `/fusion/static_points`, deduped to `0.03 m` grid).
       - Also stores a coarse 2D free-space polygon / angular min-range array (e.g. 64 angular bins across Astra's `58.4°` FOV showing unobstructed depth distance where floor was seen up to `2.5 m`) for cross-modal speckle cleaning!
     - On `/map_slam` update (and optionally graph updates), checks current `T_map_odom` correction; reprojects keyframes into the current `/map_slam` grid frame using their loop-closed pose estimate (using SLAM graph nearest-node correction if `/slam_toolbox/graph_visualization` is available, falling back smoothly to `T_map_odom_latest * pose_odom` for recent frames).
  2. **Asymmetric Evidence Fusion Rules**:
     - Start output grid from `/map_slam`.
     - Accumulate `depth_hits[cell]` and `depth_free[cell]` across keyframes.
     - **Rule 1 (Thin Leg & Floor Equipment Protection)**: Any cell with `depth_hits[cell] >= depth_confirm_hits` (and NOT repeatedly traversed by free depth rays after its last hit) is set to **OCCUPIED (`100`)** — even if `/map_slam` marked it `0` (free) or `-1` (unknown) because LiDAR beams missed the 3 cm leg or passed over the 10 cm floor box!
     - **Rule 2 (360° Dynamic Human Free-Space Carving)**: Track `lidar_free_passes[cell]` incrementally from `/scan_static` (Bresenham raytracing from robot cell to `0.15 m` short of each valid scan endpoint). If a cell in `/map_slam` is occupied (`>= 50`), is NOT protected by Rule 1 (`depth_hits < depth_confirm_hits`), AND has `lidar_free_passes >= dynamic_clear_passes` accumulated *after* it was occupied, carve it back to **FREE (`0`)**!
     - **Rule 3 (Cross-Modal Speckle Cleaning)**: If a cell in `/map_slam` is an isolated 1-cell occupied speckle (0 occupied 8-neighbors) AND `depth_free[cell] >= 2` AND `depth_hits[cell] == 0`, clear it to **FREE (`0`)**!
  3. **Pure C++ Unit Tests (`src/wheeltec_fusion/test/`)**:
     - Test RANSAC ground-plane recovery under synthetic `1.5°` and `3.0°` pitch tilt (zero false floor obstacles!).
     - Test chair-leg vertical column detector + floor clutter blob filter vs random noise rejection.
     - Test person-box masking on both `LaserScan` and `16UC1` depth image.
     - Test asymmetric fusion (thin leg survives LiDAR free pass; dynamic ghost carved; isolated speckle cleared).

### 2. Zero-Copy Composable Nav2 + `twist_mux` + `collision_monitor` Configs & Launch (`sim/config/` & `sim/launch/`)
- `sim/config/slam_v2.yaml`: `motion_gated_slam` (`wheeltec_slam`) using `scan_topic: /scan_static`, `odom_frame: odom_combined`, `base_frame: base_footprint`, `map_frame: map`, `throttle_scans: 1`, `minimum_travel_distance: 0.0`, `stationary_keyframe_distance: 0.03`, `minimum_travel_heading: 0.10`, `map_update_interval: 0.5`, `resolution: 0.05`, `use_sim_time: true`.
- `sim/config/nav2_v2.yaml`:
  - Footprint (BOTH local & global costmaps): `"[[-0.150, -0.118], [-0.150, 0.119], [0.146, 0.119], [0.146, -0.118]]"`, `footprint_padding: 0.015`.
  - **`local_costmap`**: `global_frame: odom_combined`, `robot_base_frame: base_footprint`, `rolling_window: true`, `width: 3`, `height: 3`, `resolution: 0.05`, `update_frequency: 5.0`, `publish_frequency: 2.0`, `always_send_full_costmap: false`, plugins: `["obstacle_layer", "stvl_layer", "inflation_layer"]`:
    - `obstacle_layer`: `nav2_costmap_2d::ObstacleLayer` on raw `/scan` (marking + clearing).
    - `stvl_layer`: `spatio_temporal_voxel_layer/SpatioTemporalVoxelLayer` on `/fusion/obstacle_points` (`PointCloud2`), `voxel_decay: 8.0`, `decay_model: 0`, `voxel_size: 0.05`, `origin_z: 0.0`, `max_obstacle_height: 1.8`, `mark_threshold: 0`, **`clearing: false`** (time-decay clearing protects Astra's `< 0.65 m` dead zone!).
    - `inflation_layer`: `inflation_radius: 0.28`, `cost_scaling_factor: 4.0`.
  - **`global_costmap`**: `global_frame: map`, `robot_base_frame: base_footprint`, `resolution: 0.05`, `track_unknown_space: true`, `always_send_full_costmap: false`, plugins: `["static_layer", "obstacle_layer", "inflation_layer"]` (`static_layer` reads fused `/map`, `obstacle_layer` reads raw `/scan`, `inflation_radius: 0.28`, `cost_scaling_factor: 4.0`).
  - **`controller_server`**: `controller_frequency: 15.0`, `odom_topic: /odom_combined`, `RotationShimController` wrapping `RegulatedPurePursuitController` (`desired_linear_vel: 0.22`, `lookahead_dist: 0.35`, `rotate_to_heading_min_angle: 0.55`, `rotate_to_heading_angular_vel: 0.40`, `max_angular_accel: 0.9`, `allow_reversing: false`, `use_collision_detection: true`, `use_cost_regulated_linear_velocity_scaling: true`, `xy_goal_tolerance: 0.12`, `yaw_goal_tolerance: 3.14159`).
  - **`planner_server`**: `NavfnPlanner` (`use_astar: true`, `allow_unknown: false`, `tolerance: 0.15`).
  - **`bt_navigator`**, **`behavior_server`** (`spin`, `backup`, `wait`), **`map_saver_server`** — ONLY load needed servers (NO unused `smoother_server` or `waypoint_follower`!).
- `sim/config/twist_mux.yaml`: Topics `teleop` (`/cmd_vel_teleop`, timeout `0.5`, priority `100`), `navigation` (`/cmd_vel_nav`, timeout `0.5`, priority `50`), lock `e_stop` (`/e_stop`, timeout `0.0`, priority `255`). Output remapped to `/cmd_vel_mux`.
- `sim/config/collision_monitor.yaml`: `cmd_vel_in_topic: /cmd_vel_mux`, `cmd_vel_out_topic: /cmd_vel`, `base_frame_id: base_footprint`, `odom_frame_id: odom_combined`, polygon `StopZone` (`[0.18, 0.145, 0.18, -0.145, -0.18, -0.145, -0.18, 0.145]`, `action_type: stop`, `max_points: 2`), `SlowdownZone` (`[0.32, 0.22, 0.32, -0.22, -0.22, -0.22, -0.22, 0.22]`, `action_type: slowdown`, `slowdown_ratio: 0.45`), observation sources: raw `/scan` + `/fusion/obstacle_points` (`pointcloud`).
- `sim/launch/sim_stack.launch.py`:
  - Includes `sim_world.launch.py` (forwarding `tier`, `gui`, `seed`, `camera_pitch_deg`, `camera_pitch_error_deg`, `skid_noise`, `dropout`).
  - **Container 1 (`perception_container`, `component_container_mt`)**: `DynamicMaskNode`, `AstraObstacleFilterNode`, `PoseGraphMapFuserNode` (`use_intra_process_comms: true`).
  - **`motion_gated_slam`** (`wheeltec_slam`, remapping `/map → /map_slam`).
  - **Container 2 (`nav2_container`, `component_container_isolated`)**: `controller_server`, `planner_server`, `behavior_server`, `bt_navigator`, `map_saver_server`, `lifecycle_manager_nav2` (`use_intra_process_comms: true`, remapping controller/behavior `cmd_vel → /cmd_vel_nav`).
  - **Safety layer**: `twist_mux` + `nav2_collision_monitor` (managed via lifecycle).

### 3. Automated Headless Verification Suite (`sim/eval/verify_fusion_m2.py`)
Runs inside WSL2 after `colcon build` & `colcon test`:
1. **Build & C++ Unit Tests**: `colcon build` + `colcon test` for `wheeltec_slam` and `wheeltec_fusion` — **100% PASS**.
2. **Tier 1 (`tier1_thin_legs`) Live Fusion Test**: Drives a short scripted inspection path (or Nav2 waypoints) past chairs and tables; asserts:
   - Fused `/map` `thin_leg_recall` on observed chairs **>= 0.85** AND strictly beats raw `/map_slam` recall!
   - `AstraObstacleFilterNode` avg latency **< 5.0 ms/frame**, `PoseGraphMapFuserNode` avg latency **< 10.0 ms/update**.
3. **Tier 2 (`tier2_floor_clutter`, WITH `camera_pitch_error_deg:=1.5`!) Live Tilt-Resilience & Narrow-Aisle Nav2 Test**:
   - Proves online RANSAC ground calibration eliminates the uncalibrated 1.5° tilt (floor does NOT become a phantom wall!).
   - Proves observed low floor equipment (< 15 cm) recall in `/map` **>= 0.85** (vs ~0% in `/map_slam`).
   - Sends a real Nav2 `NavigateToPose` goal through a `~0.52 m` aisle / around low floor clutter → **SUCCEEDS with 0 collisions** (checked via `sim/eval/metrics.py::check_collisions`)!
4. **Tier 3 (`tier3_dynamic_humans`) Live Anti-Ghosting & Human-Avoidance Test**:
   - Runs while `human_actor_1..3` walk across LiDAR & Astra FOV; asserts:
     - `/map` `dynamic_ghost_ratio` **< 0.02** (strictly cleaner than unmasked baseline);
     - `/local_costmap/costmap` DOES mark a walking human when within `2.0 m` (proving humans are NOT blinded from real-time collision avoidance!).
5. Confirms zero stray processes left running after script exit.

---

## Hard Constraints

- Do **NOT** weaken acceptance thresholds or fake/hardcode coordinates from `.meta.json` inside `src/wheeltec_fusion/`. Fusion nodes may ONLY consume ROS sensor topics & TF!
- Do **NOT** connect to the real robot (`192.168.0.100`) or push git commits.
- Keep code modular, clean, C++17 idiomatic, and zero 6.2Sol bloat.
