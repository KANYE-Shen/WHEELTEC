# Work Order M3: Vectorized ESDF Autonomous Explorer & Astra Active Gaze (`wheeltec_explore`)

**Owner**: Builder (GPT 6.3 Astra via Codex)  
**Reviewer / Gatekeeper**: Architect (Antigravity)  
**Branch**: `refactor/v2-clean`  
**Repo Root (Windows)**: `D:\虚拟c盘\WHEELTEC` (WSL2 path: `/mnt/d/虚拟c盘/WHEELTEC`)  
**WSL2 Build Workspace**: `/home/wheeltec/wheeltec_sim_ws` (build packages via `colcon build --base-paths /mnt/d/虚拟c盘/WHEELTEC/src --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release`)

---

## Objective

Implement **Stage 1 Full Autonomy** (`src/wheeltec_explore`) that explores unknown, cluttered, dynamic indoor labs completely autonomously from boot to saved map:
1. **Blazing-Fast Vectorized ESDF Frontier + Astra Coverage Planner (`< 15 ms/cycle`)**: Uses OpenCV `cv2.distanceTransform` + `cv2.connectedComponentsWithStats` + NumPy (ZERO pure-Python per-cell grid loops!).
2. **Sensor-Asymmetry-Aware Next-Best-View (NBV) Exploration**:
   - LiDAR (`360°`, `12 m`, `z = 16.1 cm`) quickly marks walls as known, even in open rooms, while missing low `< 15 cm` floor equipment and thin `2–3 cm` legs.
   - Astra Pro (`58.4°` HFOV, `[0.62 m, 2.50 m]` reliable range, `< 0.60 m` blind zone) sees all low floor equipment and thin legs.
   - Therefore the explorer drives **BOTH** classic `free ↔ unknown` frontiers **AND** Astra-uninspected known-space viewpoints so the entire reachable room is genuinely swept by Astra Pro!
3. **Effective Astra Pro Active Gaze (Replaces Broken Legacy Rotation)**:
   - Unlike legacy 6.2Sol (which required *every* cell in a radius == `0`, so the robot almost never rotated), active gaze uses **real ESDF clearance (`>= 0.21 m`)** around the `mini_4wd` footprint (`r = 0.191 m`).
   - Startup safe 360° Astra sweep at spawn clears the rear 150–180° LiDAR blind sector and maps surrounding low clutter BEFORE translating forward (avoiding blind-zone collisions with `< 0.60 m` floor items directly ahead of spawn!).
   - Mid-exploration **Saccade-Gaze** targets isolated/small occupied LiDAR clusters (`1–6` cells, typical of thin chair/tripod legs or speckles) inside Astra's golden range `[0.75 m, 2.40 m]` outside current `58.4°` FOV, rotating via Nav2 `Spin` (collision-checked by `collision_monitor`!) with a `60 s` spatial cooldown (`0.35 m` cells) and `0.40 s` dwell so `wheeltec_fusion` locks in `>= 2` depth hits!
4. **Auto-Save Stage 1 → Stage 2 Handoff**:
   - On exploration completion (or `/explore/save_map`), automatically saves BOTH the Astra-fused 2D map (`.yaml` + `.pgm` via `/map_saver_server/save_map`) AND the loop-closed SLAM pose graph (`.posegraph` + `.data` via `/slam_toolbox/serialize_pose_graph`).

---

## Exact Deliverables

### 1. ROS 2 Package `src/wheeltec_explore/` (`ament_python`, zero bloat)

Required files:
- `src/wheeltec_explore/package.xml`, `setup.py`, `setup.cfg`, `resource/wheeltec_explore`
- `src/wheeltec_explore/wheeltec_explore/__init__.py`
- `src/wheeltec_explore/wheeltec_explore/esdf_planner.py` — Pure, ROS-independent vectorized planner module (NumPy + OpenCV C++ bindings ONLY, zero Python cell-by-cell loops!).
- `src/wheeltec_explore/wheeltec_explore/explorer_node.py` — Clean state-machine ROS 2 node (`explorer_node` entry point).
- `src/wheeltec_explore/test/test_esdf_planner.py` — Thorough pytest unit tests & latency benchmark (`< 10 ms/cycle` on `200×200` map).

#### Core Planner (`esdf_planner.py`) Requirements
1. **Vectorized ESDF & Reachability**:
   - Input: `/map` `int8` array `(H, W)`, resolution `res`, map origin `(ox, oy, oyaw)`, robot pose `(rx, ry, ryaw)`.
   - `occupied = (grid >= 50)`, `free = (grid >= 0) & (grid < 50)`, `unknown = (grid < 0)`.
   - `esdf_m = cv2.distanceTransform((~occupied).astype(np.uint8), cv2.DIST_L2, 5) * res`.
   - `safe = free & (esdf_m >= safe_clearance_m)` (default `0.22 m`; allow narrow-aisle fallback to `0.195 m` if needed).
   - Connected component of `safe` containing the robot cell (or nearest safe cell within `0.45 m` of robot) via `cv2.connectedComponents(..., connectivity=8)` → guarantees every planned target is physically reachable!
2. **Vectorized Astra Coverage Map (`AstraCoverage`)**:
   - Stores a `uint8` bitmap aligned to the current `/map` grid (`0 = uninspected`, `1 = inspected by Astra`).
   - **Resize/Origin-Shift Safe**: Whenever `/map` width, height, origin, or resolution changes, cleanly remaps all `1` entries into the new grid via vectorized NumPy coordinate projection (zero data loss on SLAM map expansion!).
   - **Fast Update (`< 0.5 ms`)**: Given robot pose `(rx, ry, ryaw)` in `map` frame and `/fusion/floor_ranges` (64 bins across `58.4°` HFOV, `[0.65 m, 2.50 m]`) plus optional static depth obstacle endpoints (`[0.62 m, 2.50 m]`), draws the observed visible wedge (polygon/triangles between `0.62 m` and `min(r_bin, 2.45 m)` per angular sector, clipped at obstacles) onto `astra_seen` using `cv2.fillConvexPoly` / `cv2.polylines`!
   - Computes `astra_coverage_ratio = (free & (astra_seen > 0)).sum() / max(1, free.sum())` over the reachable free component (or all reachable free cells with `esdf_m >= 0.05 m`).
3. **Target Selection (`plan_next_target`)**:
   - Returns structured plan + timing `plan_ms`:
     - **Priority 1 — Active Astra Saccade-Gaze** (when `gaze_enabled` and `esdf_m(robot) >= 0.21 m`):
       - Find small/thin obstacle clusters on `/map` (`cv2.connectedComponentsWithStats(occupied, 8)`, `1 <= area <= 8` cells — characteristic of thin chair/tripod legs and isolated LiDAR speckles) OR uninspected wall/object edges whose distance from robot is in **`[0.75 m, 2.40 m]`**, whose azimuth is **outside current Astra `±29.2°` FOV**, whose 1-cell neighborhood is NOT yet confirmed in `astra_seen` (or has an unconfirmed small cluster), and whose `0.35 m` spatial bin is NOT in the **`60 s` cooldown table**, with unobstructed line-of-sight from robot (`occupied` cells along ray excluding target cluster == 0).
       - Returns a `GAZE` target `(target_x, target_y, target_yaw)` so the node spins in place via Nav2 `Spin` to point Astra directly at the cluster!
     - **Priority 2 — Unknown-Space Frontiers**:
       - `frontier = free & (cv2.dilate(unknown.astype(np.uint8), kernel3) > 0)`.
       - Cluster via `cv2.connectedComponentsWithStats(frontier, 8)`, filter `area >= min_frontier_cells` (default `4`).
       - Exclude blacklisted targets (vectorized distance mask to blacklist entries).
       - For each cluster, pick a reachable standoff viewpoint in `reachable_safe` at distance `[0.65 m, 1.80 m]` from cluster centroid (preferring already-Astra-inspected safe cells when leaving spawn!) with highest ESDF clearance and facing the cluster.
       - Score by information gain / travel cost: `(size ** 0.7) * (1.0 + 0.5 * clearance) / (dist + 0.6)`.
     - **Priority 3 — Astra-Uncovered Interior Viewpoints (Next-Best-View)**:
       - `uninspected = reachable_free_band & (astra_seen == 0)` (include reachable free space plus nearby thin-leg / obstacle boundaries within `0.35 m` of reachable free space so chairs along room edges get inspected!).
       - Cluster via `cv2.connectedComponentsWithStats`, filter `area >= min_uncovered_cells` (default `12`).
       - For each non-blacklisted cluster, select the best reachable standoff viewpoint `v` in `reachable_safe` at **`[1.00 m, 2.20 m]`** from cluster centroid `c` with unobstructed line-of-sight (`occupied` not blocking `v → c`), maximizing `(cluster_area ** 0.7) * (1.0 + 0.5 * esdf(v)) / (dist(robot, v) + 0.6)`, with `target_yaw = atan2(c_y - v_y, c_x - v_x)`.
       - Bonus for startup safety: during the first move out of spawn, strongly prefer viewpoints whose approach line lies inside already `astra_seen` cells so the robot NEVER drives blindly into its `< 0.60 m` front dead zone!
     - **Priority 4 — Completion**:
       - When no valid non-blacklisted unknown frontiers remain AND (`astra_coverage_ratio >= target_astra_coverage` (default `0.85`) OR no reachable non-blacklisted uninspected clusters remain), return `DONE`.

#### Explorer Node (`explorer_node.py`) Requirements
- **Subscriptions**:
  - `/map` (`nav_msgs/msg/OccupancyGrid`, Transient Local QoS)
  - `/fusion/floor_ranges` (`sensor_msgs/msg/LaserScan`, SensorDataQoS)
  - `/fusion/static_points` (`sensor_msgs/msg/PointCloud2`, SensorDataQoS) — optional supplement for marking confirmed obstacle cells in `astra_seen`
  - `/perception/person_boxes` (`std_msgs/msg/String`) — awareness of active nearby humans (if a human is currently close `< 1.3 m`, avoid triggering long stationary dwells in their path; wait cleanly or yield!)
  - TF `map → base_footprint`
- **Action Clients**:
  - `/navigate_to_pose` (`nav2_msgs/action/NavigateToPose`)
  - `/spin` (`nav2_msgs/action/Spin`)
- **Service Clients**:
  - `/map_saver_server/save_map` (`nav2_msgs/srv/SaveMap`, configurable via `map_saver_service`)
  - `/slam_toolbox/serialize_pose_graph` (`slam_toolbox/srv/SerializePoseGraph`, configurable via `serialize_service`)
- **Services Provided**:
  - `/explore/start` (`std_srvs/srv/Trigger`)
  - `/explore/stop` (`std_srvs/srv/Trigger`)
  - `/explore/save_map` (`std_srvs/srv/Trigger`)
- **Publications**:
  - `/explore/status` (`std_msgs/msg/String`, JSON at `2 Hz` + on state transitions):
    `{"state": "IDLE|STARTUP_SWEEP|EXPLORING|GAZING|ALIGNING|RETURNING|SAVING|COMPLETED|STOPPED", "coverage_ratio": float, "astra_coverage_ratio": float, "frontier_count": int, "uncovered_count": int, "gaze_count": int, "plan_ms": float, "target": [x, y, yaw] | null, "saved_prefix": str, "reason": str}`
  - `/explore/gaze_cone` (`visualization_msgs/msg/Marker`, triangle list / line strip showing active Astra `58.4° × 2.4 m` gaze cone in `map` frame — consumed by RViz & M4 Web UI).
  - `/explore/plan_ms` (`std_msgs/msg/Float64`) — published every planning cycle for benchmarking.
- **State Machine Behavior**:
  1. **Startup Safe 360° Sweep (`STARTUP_SWEEP`)**: Once `/map`, TF `map → base_footprint`, and `/spin` & `/navigate_to_pose` servers are ready, perform 4 controlled `~90°` Nav2 `Spin` steps (dwelling `0.45 s` after each step so `wheeltec_fusion` collects `>= 5` static depth frames per quadrant and `AstraCoverage` records all 360° `[0.65 m, 2.45 m]` around spawn!).
  2. **Exploration Loop (`EXPLORING` / `GAZING` / `ALIGNING`)**:
     - Plans at `1–2 Hz` when idle (and monitors progress while a goal is active — never runs heavy planning at high frequency!).
     - When `GAZE` is selected: executes Nav2 `Spin` by shortest signed yaw delta to `target_yaw`, dwells `0.45 s`, records spatial cooldown (`60 s`), increments `gaze_count`, publishes gaze cone marker!
     - When `FRONTIER` or `COVERAGE` is selected: sends `NavigateToPose` to `(vx, vy, target_yaw)`. Once `NavigateToPose` succeeds, if `|angle_diff(current_yaw, target_yaw)| > 0.32 rad`, enters `ALIGNING` and runs a quick Nav2 `Spin` to point Astra at `target_yaw` + `0.40 s` dwell!
     - **Dynamic Human & Stuck Handling**:
       - Goal timeout `30 s`; no-progress watchdog `12 s` (`< 0.08 m` motion — generous enough to wait patiently while a walking human crosses an aisle in Tier 3/4!).
       - On failure/abort/timeout: blacklist target (`0.45 m` radius for `90 s`, permanent on 2nd failure), cancel cleanly, immediately replan.
       - Never send invalid/NaN goals or goals inside occupied cells.
       - Note on Nav2 `Spin` in tight spaces: `behavior_server` `Spin` uses local costmap collision checking (`simulate_ahead_time`). If a Spin aborts because a human or nearby leg enters the local footprint check, handle gracefully without crashing (skip that gaze and continue exploring!).
  3. **Completion & Auto-Save (`RETURNING` → `SAVING` → `COMPLETED`)**:
     - When planner returns `DONE` (or `explore_timeout_s` elapses):
       - If `return_to_start` is true, navigate back toward spawn `(0, 0)` (best effort, don't fail completion if blocked).
       - If `auto_save` is true, call `/map_saver_server/save_map` (`map_topic: '/map'`, `map_url: map_save_prefix`, `image_format: 'pgm'`, `map_mode: 'trinary'`, `free_thresh: 0.25`, `occupied_thresh: 0.65`) AND `/slam_toolbox/serialize_pose_graph` (`filename: map_save_prefix`).
       - Set state to `COMPLETED` and stop sending goals!
- **Parameters (Clean & Tunable)**:
  - `autostart: false`, `auto_save: true`, `return_to_start: false`, `map_save_prefix: '/tmp/wheeltec_map'`
  - `safe_clearance_m: 0.22`, `min_frontier_cells: 4`, `min_uncovered_cells: 12`, `target_astra_coverage: 0.85`
  - `gaze_enabled: true`, `gaze_cooldown_s: 60.0`, `gaze_min_range_m: 0.75`, `gaze_max_range_m: 2.40`
  - `explore_timeout_s: 220.0`, `goal_timeout_s: 30.0`, `no_progress_timeout_s: 12.0`
  - `map_saver_service: '/map_saver_server/save_map'`, `serialize_service: '/slam_toolbox/serialize_pose_graph'`

### 2. Simulation Stack Integration (`sim/launch/sim_stack.launch.py` & `sim/config/explore_v2.yaml`)
- Add `sim/config/explore_v2.yaml` with clean default parameters for Stage 1 simulation.
- Update `sim/launch/sim_stack.launch.py` to accept:
  - `explore:=false` (when `true`, launches `wheeltec_explore` `explorer_node` with `use_sim_time:=true`, `autostart:=true`, `map_save_prefix:=LaunchConfiguration('map_save_prefix')`)
  - `map_save_prefix:=/tmp/wheeltec_stage1`
  - Keep existing `verify_fusion_m2.py` 100% compatible and passing!
- Check `nav2_v2.yaml` if any minor tuning helps autonomous exploration in Tier 3/4 (e.g., `behavior_server` `spin` `simulate_ahead_time`, `local_costmap` / `global_costmap` parameters), while preserving exact `mini_4wd` footprint (`[[-0.150, -0.118], [-0.150, 0.119], [0.146, 0.119], [0.146, -0.118]]`), STVL `clearing: false`, and M2 passing 100%!

### 3. Automated Headless Full-Autonomy Verification Suite (`sim/eval/verify_explore_m3.py`)
Runs inside WSL2 (accepting optional tier selector args like `1 2 3 4`, defaulting to all `1 2 3 4`):
1. **Zero Teleop / Zero Hardcoded Waypoints**: Launches `sim_stack.launch.py` with `explore:=true` (and `camera_pitch_error_deg:=1.5` on Tier 2 and Tier 4!) and lets `wheeltec_explore` map the entire world autonomously from spawn to `COMPLETED`!
2. **Per-Tier Acceptance Gates (Strict — DO NOT WEAKEN)**:
   - **All 4 Tiers (`tier1_thin_legs`, `tier2_floor_clutter`, `tier3_dynamic_humans`, `tier4_extreme_lab`)**:
     - Explorer reaches `state == "COMPLETED"` autonomously within sim-time budget (`180 s` Tier 1–3, `260 s` Tier 4).
     - Mean `plan_ms < 20.0 ms` (`len(plan_ms) >= 5`).
     - Active Astra Gaze verified: `gaze_count >= 2`.
     - Auto-saved artifacts exist & non-empty on disk: `<prefix>.yaml`, `<prefix>.pgm`, `<prefix>.posegraph`, `<prefix>.data`.
     - **0 collisions**: `metrics.check_collisions(trajectory, meta, FOOTPRINT) == []` across the ENTIRE autonomous exploration run (walls + thin legs + low floor clutter + moving human actors!).
     - **Wall accuracy**: `metrics.wall_accuracy_p95(map, meta) <= 0.08` m (`<= 0.10` m max on Tier 4 with 3% dropout & skid noise).
   - **Tier 1 (`tier1_thin_legs`)**: `metrics.thin_leg_recall(map, meta) >= 0.90` across all 38 legs in the room!
   - **Tier 2 (`tier2_floor_clutter`, `camera_pitch_error_deg:=1.5`)**: `metrics.floor_clutter_recall(map, meta) >= 0.90` (at least 11/12 floor cases!), `thin_leg_recall >= 0.85`, RANSAC pitch verified (`|pitch - 1.5| < 0.25`).
   - **Tier 3 (`tier3_dynamic_humans`)**: `metrics.dynamic_ghost_ratio(map, meta) < 0.005` (`< 0.5%`!), `floor_clutter_recall >= 0.85`, all 3 walking humans actively moving (`> 1.0 m` travel).
   - **Tier 4 (`tier4_extreme_lab`, `camera_pitch_error_deg:=1.5`, `dropout:=auto` (3%), `skid_noise:=1.0`)**:
     - `thin_leg_recall >= 0.85` (across all 49 legs across rooms!),
     - `floor_clutter_recall >= 0.85` (across all 15 low floor cases!),
     - `dynamic_ghost_ratio < 0.01` (aim `< 0.005`),
     - `0` collisions!
3. Clean teardown with zero stray processes (`ign`, `gz`, `ros2`, `nav2`, `explorer_node`) left running.
   - Note: Also make sure teardown cleanly handles `ros2 launch` SIGINT shutdown (if `lifecycle_manager_nav2` shutdown completes and process group empties cleanly, avoid flaky returncode=1 race on SIGINT while still catching real mid-run crashes!).

---

## Hard Constraints

- **ZERO pure-Python grid cell loops** (`for y in range(h): for x in range(w): ...`) in `wheeltec_explore`! Everything over grids MUST be vectorized NumPy / OpenCV C++ calls.
- **ZERO cheating**: `src/wheeltec_explore/` may NEVER read `.meta.json` or hardcode world coordinates/bounds/spawn offsets. It MUST work purely from ROS 2 topics (`/map`, `/fusion/*`, `/perception/person_boxes`, TF) so it runs identically on the real RDK X5 robot in M5!
- Do **NOT** connect to the real robot (`192.168.0.100`) or commit/push git changes (leave working tree ready for Architect audit & independent verification).
- Keep code modular, crisp, readable, and completely free of 6.2Sol defensive bloat.
