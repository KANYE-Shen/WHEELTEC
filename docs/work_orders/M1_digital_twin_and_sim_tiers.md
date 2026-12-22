# Work Order M1: 1:1 Digital Twin (`mini_4wd_sim`) & 4-Tier Extreme Lab Gazebo Worlds

**Owner**: Builder (GPT 6.3 Astra via Codex)  
**Reviewer / Gatekeeper**: Architect (Antigravity)  
**Branch**: `refactor/v2-clean`  
**Repo Root (Windows)**: `D:\虚拟c盘\WHEELTEC` (WSL2 path: `/mnt/d/虚拟c盘/WHEELTEC`)

---

## Objective

Build a **1:1 physically faithful Gazebo Fortress 6.18 simulation testbed** matching the real WHEELTEC `mini_4wd` + `ls_N10Plus` 2D LiDAR + Orbbec Astra Pro RGB-D + STM32 IMU hardware verified in `docs/robot_inventory.md`, together with **4 progressive extreme-lab SDF worlds (Tier 1 to Tier 4)** and a **headless automated sensor & ground-truth evaluation harness**.

---

## Exact Deliverables (Files to Create)

### 1. 1:1 Digital Twin Model: `sim/models/mini_4wd_sim/`
- `sim/models/mini_4wd_sim/model.config`
- `sim/models/mini_4wd_sim/model.sdf`:
  - Exact chassis geometry matching `mini_4wd_robot.urdf`:
    - Footprint `0.296 m × 0.237 m` (body centered slightly shifted per `[-0.150, +0.146] × [-0.118, +0.119]`), total mass ~3.5 kg.
    - 4 rubber wheels (`lf_wheel`, `lb_wheel`, `rf_wheel`, `rb_wheel`) at `x = +0.079 / -0.093`, `y = ±0.091`, wheel radius `0.032 m`, width `0.028 m`, `base_footprint → base_link` height `z = 0.0682 m`.
    - `gz::sim::systems::DiffDrive` controlling left pair (`lf_wheel_joint`, `lb_wheel_joint`) and right pair (`rf_wheel_joint`, `rb_wheel_joint`), `wheel_separation = 0.182`, `wheel_radius = 0.032`, `odom_publish_frequency = 30`, listening on `/cmd_vel`, publishing raw wheel odom on `/sim/odom_raw` (`frame_id: odom_combined`, `child_frame_id: base_footprint`) — **NOTE: Do NOT publish TF directly from DiffDrive; EKF (`robot_localization`) will publish `odom_combined → base_footprint` TF just like the real robot!**
  - **Sensor 1: 2D LiDAR (`ls_N10Plus`)** mounted at `base_link + (0.03163, 0.00009, 0.09292)` (ground height `0.1611 m`):
    - `gpu_lidar`, `update_rate: 10`, `540` horizontal samples over `[-pi, +pi]`, `range: [0.15, 12.0]`, topic `/sim/scan_raw`.
  - **Sensor 2: Orbbec Astra Pro RGB-D** mounted at `base_link + (0.10709, 0.00032, 0.07670)` (ground height `0.1449 m`):
    - `rgbd_camera` (or paired `depth_camera` + `camera` if cleaner with Ogre1 — verify in WSL2 Gazebo Fortress with `--render-engine ogre`!), `update_rate: 15`, `width: 320`, `height: 240`, `horizontal_fov: 1.01927` (`58.4°`), `clip: [0.1, 8.0]`, topic `/sim/camera`.
  - **Sensor 3: Onboard STM32 IMU** mounted at `base_link + (0, 0, 0)`:
    - `imu` sensor plugin (`gz::sim::systems::Imu`), `update_rate: 50`, topic `/sim/imu_raw`.

### 2. Simulation Sensor Realism & Perception Emulator Node: `sim/scripts/sim_sensor_adapter.py`
A clean, fast, vectorized (NumPy) ROS 2 node (`use_sim_time:=true`) that transforms raw Gazebo topics into the **exact RDK X5 real-robot topic contract** (`ARCHITECTURE.md` Section 2):
- **LiDAR (`/sim/scan_raw` → `/scan`)**:
  - Sets `header.frame_id = "laser"`.
  - Applies the exact real-robot `ls_N10Plus` **30° masked blind sector `[150°, 180°]`** (`NaN` / `inf`).
  - Adds configurable Gaussian range noise (`sigma = 0.01 m`) + optional dropout rate (seedable RNG for deterministic Tier 4 testing).
- **Astra Depth (`/sim/camera/depth_image` → `/camera/depth/image_raw` & `/camera/depth/camera_info`)**:
  - Sets `header.frame_id = "camera_depth_optical_frame"`.
  - Converts float32 meters to **`16UC1` millimeters** (matching real `astra_camera`!).
  - **Enforces exact Astra Pro physics**:
    - Any pixel with `depth < 0.60 m` or `depth > 4.50 m` or non-finite → **`0`** (exact Astra 0.60 m dead zone!).
    - Adds realistic quadratic structured-light depth noise `sigma_z = 0.0025 * z^2` (vectorized NumPy, `< 1 ms/frame`).
    - Optional configurable camera pitch perturbation (`camera_pitch_deg`, default `0.0`, Tier 4 tests `1.5°`!).
- **Astra Color (`/sim/camera/image` → `/camera/color/image_raw`)**:
  - Repackages/relays with `header.frame_id = "camera_color_optical_frame"`.
- **4WD Rubber Skid-Steer Odom Realism (`/sim/odom_raw` → `/odom`)**:
  - Adds configurable rotational skid-steer bias/slip noise when `|angular.z| > 0.05` (simulating 4 rubber wheels scrubbing on floor), with realistic high yaw covariance (`twist.covariance[35] = 0.5`), while `/imu/data_raw` (relayed from `/sim/imu_raw`) has tight yaw covariance (`1e-4`), letting `robot_localization` EKF demonstrate IMU-dominated yaw recovery!
- **BPU-Contract Person Detector Emulator (`/simulation/dynamic_poses` + `/camera/depth/image_raw` → `/perception/person_boxes`)**:
  - Reads Gazebo dynamic actor poses (all model names starting with `human_actor_`) and robot pose from `/simulation/dynamic_poses`.
  - Projects each actor's 3D bounding cylinder (`radius = 0.24 m`, `height = 1.70 m`) into `camera_depth_optical_frame` using the exact camera intrinsics (`fx, fy, cx, cy` for `320×240`, `58.4° HFOV`).
  - Performs occlusion check against the current depth image (only emits a box if the actor is within `[0.6 m, 5.0 m]`, inside FOV, and not completely occluded behind a wall!).
  - Publishes `std_msgs/String` JSON on `/perception/person_boxes` matching `ARCHITECTURE.md`:
    ```json
    {"stamp": 12.345, "frame_id": "camera_depth_optical_frame", "width": 320, "height": 240, "boxes": [{"u1": 110, "v1": 20, "u2": 165, "v2": 235, "score": 0.95, "depth_m": 1.82, "label": "person"}]}
    ```
- **Static TF Broadcaster** (can be in launch via `static_transform_publisher`):
  - `base_footprint → base_link` `(0, 0, 0.0682, 0, 0, 0)`
  - `base_link → laser` `(0.03163, 0.00009, 0.09292, 0, 0, 0)`
  - `base_link → camera_link` `(0.10709, 0.00032, 0.07670, 0, 0, 0)`
  - `camera_link → camera_depth_optical_frame` `(0, 0, 0, -pi/2, 0, -pi/2)`
  - `camera_link → camera_color_optical_frame` `(0, 0, 0, -pi/2, 0, -pi/2)`
  - `base_link → gyro_link` `(0, 0, 0, 0, 0, 0)`

### 3. 4 Progressive Extreme Lab Worlds (`sim/worlds/`) + World Metadata JSON (`sim/worlds/*.meta.json`)
Use a clean Python world generator (`sim/scripts/generate_worlds.py`) so every world SDF AND its matching ground-truth metadata JSON (exact coordinates of walls, thin chair legs, low floor equipment, and actor paths for automated scoring!) stay 100% in sync!
**CRITICAL**: Every SDF world MUST include:
- `<plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>`
- `<plugin filename="ignition-gazebo-user-commands-system" name="ignition::gazebo::systems::UserCommands"/>`
- `<plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster"/>`
- `<plugin filename="ignition-gazebo-sensors-system" name="ignition::gazebo::systems::Sensors"><render_engine>ogre</render_engine></plugin>` (MUST be `ogre`, NOT `ogre2`!)
- `<plugin filename="ignition-gazebo-imu-system" name="ignition::gazebo::systems::Imu"/>`

The 4 generated worlds:
1. **`sim/worlds/tier1_thin_legs.sdf`** (+ `.meta.json`):
   - `6.0 m × 6.0 m` enclosed lab room.
   - 6 four-legged chairs (`leg radius = 0.015 m` / diameter `3 cm`, seat at `z = 0.45 m`, legs spanning `z = 0..0.45 m`), 2 slender camera/instrument tripods (3 angled/vertical `0.012 m` legs), and 2 overhanging lab tables (tabletop at `z = 0.72 m`, thin corner legs `0.02 m` radius).
2. **`sim/worlds/tier2_floor_clutter.sdf`** (+ `.meta.json`):
   - Builds on Tier 1 + adds **12 low-profile floor lab equipment pieces** with height **`0.06 m – 0.13 m`** (STRICTLY BELOW the `0.161 m` 2D LiDAR plane!! E.g. power strip boxes, oscilloscope carry cases, battery packs, cable reels, metal floor trays) + **narrow aisles (`0.50 m – 0.55 m` wide)** between lab benches and chairs that the real `0.296 × 0.237 m` robot CAN safely navigate through!
3. **`sim/worlds/tier3_dynamic_humans.sdf`** (+ `.meta.json`):
   - Builds on Tier 2 + adds **3 animated moving humans** (`human_actor_1`, `human_actor_2`, `human_actor_3`):
     - **Note on Ignition Gazebo 6 `<actor>` vs moving kinematic models**: Verify in WSL2 Gazebo 6.18 whether `<actor>` is visible to `gpu_lidar` and `rgbd_camera` under Ogre1! (In Gazebo Fortress, skin `<actor>` meshes are often invisible to `gpu_lidar` unless a collision/visual cylinder model is driven by `TrajectoryFollower` or a lightweight kinematic pose plugin/script!). **Make 100% sure the moving human models ARE physically visible to BOTH `gpu_lidar` and `rgbd_camera`** (e.g., use simple multi-cylinder human models — torso + 2 legs, total height `1.70 m`, radius `0.22 m` — animated smoothly along looping lab walkways via a clean Ignition/ROS pose or velocity controller, OR Gazebo `TrajectoryFollower`!). Verify in headless Gazebo that `/scan` and `/camera/depth/image_raw` actually see the moving humans!
4. **`sim/worlds/tier4_extreme_lab.sdf`** (+ `.meta.json`):
   - `8.0 m × 8.0 m` full chaotic lab with partitioned alcove/workbenches, 8 thin-legged chairs, 3 tripods, 15 low floor equipment items, narrow `0.48–0.55 m` passages, and 3 moving human models crossing front/side/corridors.

### 4. Unified Simulation Launch & Configs (`sim/config/` & `sim/launch/`)
- `sim/config/bridge.yaml`: Bridges `/clock`, `/cmd_vel`, `/sim/scan_raw`, `/sim/odom_raw`, `/sim/imu_raw`, `/sim/camera/image`, `/sim/camera/depth_image`, `/sim/camera/camera_info`, and `/world/<world>/dynamic_pose/info` (or per-world dynamic topic).
- `sim/config/ekf_sim.yaml`: `robot_localization` `ekf_node` at **30 Hz**, `odom_frame: odom_combined`, `base_link_frame: base_footprint`, `world_frame: odom_combined`, `two_d_mode: true`, fusing `/odom` (`vx, vy` ONLY — `yaw_vel: false`!) + `/imu/data_raw` (`yaw: true, yaw_vel: true`!) so IMU dominates yaw just like our v2 real robot design!
- `sim/launch/sim_world.launch.py`: Launches headless (`gui:=false` default) or GUI (`gui:=true`) Gazebo Fortress (`ign gazebo -r -v 3 --render-engine ogre`), `ros_gz_bridge`, `sim_sensor_adapter.py`, static TFs, and `ekf_node`. Must accept `tier:=tier1_thin_legs|tier2_floor_clutter|tier3_dynamic_humans|tier4_extreme_lab`, `seed:=0`, `camera_pitch_deg:=0.0`, `skid_noise:=1.0`.

### 5. Automated Headless Verification & Scoring Skeleton (`sim/eval/`)
- `sim/eval/verify_sim_m1.py`: Automated WSL2 headless test that launches each tier (`tier1`..`tier4`) briefly (10–15 s sim time each) and asserts:
  1. `/clock`, `/scan` (~10 Hz, 540 beams, exact NaN blind sector `[150°, 180°]`), `/camera/depth/image_raw` (~15 Hz, `320×240`, `16UC1`, zero values for `< 0.60 m`, valid finite mm depths in `[600, 4500]`), `/camera/color/image_raw`, `/odom`, `/imu/data_raw`, `/odom_combined`, and full TF chain `odom_combined → base_footprint → base_link → {laser, camera_depth_optical_frame}` are ALL live and healthy!
  2. In `tier2_floor_clutter`, verifies mathematically from a captured snapshot that **low floor objects (`z < 0.15 m`) ARE visible in `/camera/depth/image_raw` while missed by `/scan`**.
  3. In `tier3_dynamic_humans`, verifies that **moving human models move over time, ARE visible in `/scan` and `/camera/depth/image_raw`, AND emit valid `/perception/person_boxes` JSON detections**!
- `sim/eval/metrics.py`: Clean reusable scoring library (using ground-truth `.meta.json`) ready for M2–M4:
  - `thin_leg_recall(grid, meta)`
  - `floor_clutter_recall(grid, meta)`
  - `dynamic_ghost_ratio(grid, meta)`
  - `wall_accuracy_p95(grid, meta)`
  - `check_collisions(trajectory_poses, meta, footprint)`

---

## Hard Constraints & Anti-Bloat Checklist

- Do **NOT** touch `src/wheeltec_slam/` or `robot/driver/command-expiry.patch`.
- Do **NOT** require Ogre2; verify everything works cleanly under WSL2 `--render-engine ogre` headless (`-s`).
- Make sure moving human models in Tier 3 & Tier 4 ACTUALLY appear in LiDAR and Depth sensors (do NOT leave invisible Gazebo `<actor>` skins!).
- Keep `sim_sensor_adapter.py` vectorized with NumPy (`< 2 ms` per depth frame).
- Run `python3 -m pytest` on `sim/eval/metrics.py` unit tests AND run `sim/eval/verify_sim_m1.py` inside WSL2 (`WHEELTEC-Ubuntu-22.04`) and verify **100% PASS** before finishing!
