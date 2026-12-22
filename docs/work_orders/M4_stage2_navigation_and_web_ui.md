# Work Order M4: Stage 2 Localization + Lightweight Web Binary-WS Click-to-Navigate (`web/` + Tier 4 E2E Gate)

**Owner**: Builder (GPT 6.3 Astra via Codex, single-session / no subagents)  
**Reviewer / Gatekeeper**: Architect (Antigravity)  
**Branch**: `refactor/v2-clean`  
**Repo Root (Windows)**: `D:\虚拟c盘\WHEELTEC` (WSL2 path: `/mnt/d/虚拟c盘/WHEELTEC`)  
**WSL2 Build Workspace**: `/home/wheeltec/wheeltec_sim_ws`

---

## Objective

Complete **Stage 2** of the WHEELTEC v2 system and pass the **Tier 4 Full End-to-End Acceptance Gate** (Stage 1 autonomous mapping → auto-save → Stage 2 localization on the Astra-fused map → 5-point click-to-navigate via the real WebSocket backend with `< 15 cm` goal error and **0 collisions**):

1. **Stage 2 Localization Mode (`sim/config/slam_localize_v2.yaml` + `sim/launch/sim_stack.launch.py`)**:
   - Loads the **Astra-fused 2D map** (`<map_file>.yaml` / `.pgm`, containing thin legs + `< 15 cm` low floor equipment) into `nav2_map_server::MapServer` on `/map`.
   - Loads `<map_file>.posegraph` into native ROS 2 `slam_toolbox` `localization_slam_toolbox_node` consuming `/scan_static` (so walking humans never destabilize localization!), publishing `map → odom_combined` TF and accepting `/initialpose`.
   - Keeps `DynamicMaskNode` + `AstraObstacleFilterNode` running zero-copy in `perception_container` so real-time Nav2 STVL + `collision_monitor` continue protecting against walking humans & newly placed floor obstacles!
2. **Lightweight FastAPI + Single Persistent WebSocket Backend (`web/backend/`)**:
   - Revision-gated **binary PNG map frames** (>95% bandwidth reduction vs legacy JSON dumps).
   - On-demand **binary JPEG camera frames** (zero CPU/USB/network overhead when disabled).
   - Single `/ws` channel multiplexing 10 Hz compact JSON telemetry (pose, mode, `/explore/status`, `/plan`, gaze cone, nav status, E-Stop) and client commands (`goal`, `cancel`, `initialpose`, `explore`, `teleop`, `estop`, `camera`, `snapshot`).
   - Lightweight 60 s flight-recorder ring buffer capped `<= 500 MB` on disk (safe for RDK X5's 12 GB free rootfs).
   - **Zero** 6.2Sol defensive bloat, **zero** DDS graph discovery inside high-frequency timers.
3. **Crisp React + Canvas2D Frontend (`web/frontend/`)**:
   - Decodes binary PNG map once per revision into cached offscreen `ImageBitmap` (zero JS per-frame pixel loops!).
   - Interactive zoom/pan Canvas2D with **Stage 1 one-click auto-map & save** (live Astra gaze cone + coverage progress) and **Stage 2 click-and-drag to navigate** + **drag `/initialpose`** + live `/plan` path + prominent `Space` **E-STOP** + emergency WASD teleop + optional camera PiP.
   - Built with Windows Node/npm (`npm install && npm run build`) into `web/frontend/dist/` served directly by `web/backend/bridge.py`.

---

## Exact Deliverables

### 1. Stage 2 Localization Stack (`sim/config/` & `sim/launch/`)

- **`sim/config/slam_localize_v2.yaml`**:
  - Configures `slam_toolbox` (`localization_slam_toolbox_node`) with:
    - `use_sim_time: true`, `mode: localization`
    - `scan_topic: /scan_static`, `odom_frame: odom_combined`, `base_frame: base_footprint`, `map_frame: map`
    - `map_start_at_dock: true`, `transform_publish_period: 0.02`, `transform_timeout: 0.25`
    - `resolution: 0.05`, `min_laser_range: 0.16`, `max_laser_range: 12.0`
- **Update `sim/launch/sim_stack.launch.py`**:
  - Add launch arguments:
    - `mode:=mapping` (`choices=['mapping', 'localization']`)
    - `map_file:=''` (prefix without extension, e.g. `/tmp/wheeltec_stage1` — loads `<map_file>.yaml` in `map_server` and `<map_file>` in `localization_slam_toolbox_node`)
  - When `mode:=mapping`: preserve **100% existing M2 & M3 behavior** (`explore:=false` and `explore:=true` stay unchanged!).
  - When `mode:=localization`:
    - `perception_container` loads ONLY `DynamicMaskNode` and `AstraObstacleFilterNode` (do NOT load `PoseGraphMapFuserNode`, because `map_server` owns `/map`!).
    - Launch `slam_toolbox` `localization_slam_toolbox_node` with `slam_localize_v2.yaml` + `{'map_file_name': LaunchConfiguration('map_file')}`, remapping `[('/map', '/map_slam_loc')]` so it never overwrites the fused `/map`!
    - Add `('map_server', 'nav2_map_server', 'nav2_map_server::MapServer')` into `nav2_container` (with IPC disabled since `/map` is transient-local, and `yaml_filename` set to `<map_file>.yaml`) and include `'map_server'` in `lifecycle_manager_nav2`'s `node_names`!
    - Also review `nav2_v2.yaml` for Stage 2 dynamic-lab navigation: ensure `NavigateToPose` navigates cleanly around walking humans & thin legs & low clutter (note: verify whether `nav2_v2.yaml` default BT or `navigate_w_replanning_time.xml` + `SmacPlanner2D` or `NavfnPlanner` + `footprint_padding` avoids blind backup collisions into low floor clutter in Stage 2 while keeping M2 Tier 2's 0.52 m narrow-aisle test 100% PASS!).

### 2. Lightweight Web Backend (`web/backend/`)

Required files:
- `web/backend/__init__.py`
- `web/backend/recorder.py` — 60 s rolling in-memory ring buffer of compact telemetry snapshots (`deque` pruned by timestamp) with `snapshot(out_dir)` writing a compact JSONL flight log while enforcing a strict `max_dir_bytes = 500 * 1024 * 1024` (500 MB) FIFO disk cap!
- `web/backend/bridge.py` — Clean FastAPI + Uvicorn + background `rclpy` node (`wheeltec_web_bridge`) with:
  - CLI args / env config: `--host 0.0.0.0 --port 8080 --mode mapping|localization --map-dir /tmp --static-dir ../frontend/dist`
  - **ROS 2 Subscriptions**:
    - `/map` (`nav_msgs/msg/OccupancyGrid`, Transient Local) → increments `map_rev`, encodes PNG ONCE via `cv2.imencode('.png', u8_img)` where `-1 -> 127`, `0..100 -> round((100 - v) * 2.54)` (so `0 -> 254` free light, `100 -> 0` occupied black, `-1 -> 127` unknown gray!), packs binary frame: `struct.pack('<BIIIffff', 1, rev, width, height, res, ox, oy, oyaw) + png_bytes`.
    - `/explore/status` (`std_msgs/msg/String`)
    - `/plan` (`nav_msgs/msg/Path`) → downsampled polyline `[[x, y], ...]` (max ~200 points)
    - `/explore/gaze_cone` (`visualization_msgs/msg/Marker`) or computed directly from TF pose (`[x, y, yaw, 1.0193, 2.4]`)
    - `/camera/color/image_raw` (`sensor_msgs/msg/Image`, SensorDataQoS) — **lazy/gated**: only encode JPEG (quality 70, `<= 10 Hz`, prefix `b'\x02'`) when `camera_clients > 0`!
    - TF `map → base_footprint`
  - **ROS 2 Publishers / Clients**:
    - `/navigate_to_pose` (`nav2_msgs/action/NavigateToPose`) — tracks goal status (`IDLE`, `NAVIGATING`, `SUCCEEDED`, `CANCELED`, `FAILED`), active goal `[x, y, yaw]`, and `distance_remaining` from action feedback!
    - `/initialpose` (`geometry_msgs/msg/PoseWithCovarianceStamped`)
    - `/cmd_vel_teleop` (`geometry_msgs/msg/Twist`) — clamped `|vx| <= 0.35`, `|wz| <= 0.90`
    - `/e_stop` (`std_msgs/msg/Bool`, Transient Local QoS)
    - `/explore/start`, `/explore/stop`, `/explore/save_map` (`std_srvs/srv/Trigger`)
  - **WebSocket `/ws`**:
    - On connect: immediately pushes latest binary `0x01` map frame (if available) + telemetry JSON.
    - Broadcasts binary `0x01` map frame ONLY when `map_rev` increments.
    - Streams `10 Hz` compact JSON telemetry to all connected clients.
    - Handles client JSON commands (`goal`, `cancel`, `initialpose`, `explore`, `teleop`, `estop`, `camera`, `snapshot`) cleanly with validation & error reporting (never crashing on malformed JSON!).
    - When `estop` is engaged (`engaged: true`), immediately publishes `/e_stop = True`, cancels any active Nav2 goal, AND calls `/explore/stop` if exploring! While `estop == true`, `goal` and `teleop` commands are rejected cleanly.
  - **REST API**:
    - `GET /api/health` → `{"ok": true, "mode": ..., "map_rev": ..., "estop": ..., "clients": ...}`
    - `GET /api/maps` → lists saved map prefixes (`*.yaml` with matching `.pgm`) in `map_dir`
    - Static mount serving `web/frontend/dist/` at `/` (if directory exists).
- `web/backend/requirements.txt`
- `web/backend/test_backend.py` — Pytest suite testing:
  1. Binary `0x01` PNG map framing, header unpacking, round-trip pixel decoding, and **>90% size reduction vs raw JSON OccupancyGrid**;
  2. Revision gating (duplicate map revision does not re-encode/re-broadcast);
  3. On-demand JPEG camera gating (zero encoding when `camera_clients == 0`, JPEG `0x02` frame emitted when enabled);
  4. WebSocket command dispatch (`goal`, `cancel`, `initialpose`, `explore`, `teleop` velocity clamping, `estop` locking + cancel, malformed JSON resilience);
  5. Flight recorder 60 s window pruning and disk-quota FIFO eviction (`<= max_dir_bytes`).

### 3. React + Canvas2D Frontend (`web/frontend/`)

Required files:
- `web/frontend/package.json`, `vite.config.js`, `index.html`, `src/main.jsx`, `src/App.jsx`, `src/MapCanvas.jsx`, `src/wsClient.js`, `src/styles.css`
- Features:
  - Connects cleanly to `ws://<host>/ws` with auto-reconnect and status indicator.
  - Parses binary `0x01` (`DataView` little-endian `<BIIIffff` + PNG `Blob` → `createImageBitmap`) and binary `0x02` (JPEG `Blob` → camera PiP `<img>`).
  - **MapCanvas**:
    - Cached offscreen map rendering (`ctx.drawImage(bitmap, ...)`), world↔screen transforms respecting map `(ox, oy, oyaw, res)`, scroll-wheel zoom, drag pan, Fit-to-Map button.
    - Draws exact `mini_4wd` chassis footprint rectangle (`[-0.150..0.146] × [-0.118..0.119]`), heading arrow, translucent cyan Astra `58.4° × 2.4 m` gaze cone, green `/plan` path, active goal arrow, and live drag-vector preview.
    - Tool modes: **Navigate (click/drag goal)**, **Initial Pose (click/drag `/initialpose`)**, **Pan**.
  - **Controls**:
    - Prominent red **E-STOP (`Space` shortcut)** toggle button.
    - **Stage 1 section**: Start Auto-Map, Stop, Save Map, Astra coverage bar, frontier/gaze counts.
    - **Stage 2 section**: Goal status, distance remaining, Cancel Goal.
    - **Teleop + Camera + Flight Recorder**: Compact WASD hold-to-drive pad (sends `teleop` at 10 Hz while held, sends `0,0` on release), Camera PiP toggle (default OFF), Save Flight Snapshot button.
- Build verification on Windows: run `npm install` and `npm run build` in `web/frontend/`, confirming zero build errors and non-empty `web/frontend/dist/index.html` + JS/CSS bundle! (Add `web/frontend/node_modules/` and `web/frontend/dist/` handling cleanly — ignore `node_modules/` in `.gitignore`!).

### 4. Tier 4 Full End-to-End Acceptance Suite (`sim/eval/verify_e2e_m4.py`)

Runs headless inside WSL2 (`WHEELTEC-Ubuntu-22.04`) and verifies the **ENTIRE Stage 1 → Stage 2 pipeline** in `tier4_extreme_lab` (`camera_pitch_error_deg:=1.5`, `dropout:=auto` (3%), `skid_noise:=1.0`):
1. **Phase 1 — Stage 1 Autonomous Mapping**:
   - Runs `sim_stack.launch.py tier:=tier4_extreme_lab mode:=mapping explore:=true camera_pitch_error_deg:=1.5 map_save_prefix:=<tmpdir>/lab_map explore_timeout_s:=250.0`.
   - Asserts `COMPLETED`, all 4 saved files (`lab_map.{yaml,pgm,posegraph,data}`) exist and non-empty, `0` collisions, `wall_p95 <= 0.10`, `thin_leg_recall >= 0.85`, `floor_clutter_recall >= 0.85`, `dynamic_ghost_ratio < 0.01`, `plan_ms < 20.0`.
2. **Phase 2 — Stage 2 Localization + Real WebSocket Click-to-Navigate**:
   - Launches `sim_stack.launch.py tier:=tier4_extreme_lab mode:=localization map_file:=<tmpdir>/lab_map camera_pitch_error_deg:=1.5` AND `web/backend/bridge.py --mode localization --map-dir <tmpdir> --port <free_port>`.
   - Connects via real WebSocket client (`websockets`) to `ws://127.0.0.1:<port>/ws`:
     - Asserts binary `0x01` PNG map frame arrives with valid header, decodes cleanly with OpenCV, and compressed PNG bytes are **`< 10%`** of raw JSON `OccupancyGrid` size (`> 90%` bandwidth reduction!).
     - Asserts JSON telemetry arrives with valid `pose` (`mode == "localization"`), and `GET /api/health` returns `200 OK` + `/` serves the built frontend HTML!
     - Dispatches **5 diverse click-to-navigate goals** (in map coordinates corresponding to 5 well-spread safe rooms/bays across the 8×8 m Tier 4 extreme lab — e.g. SW bay, SE bay, central aisle, NE/east bay, NW bay — verified dynamically against the saved free space or fixed safe lab rooms away from clutter/walls!) via WebSocket `{"type": "goal", "x": ..., "y": ..., "yaw": ...}`:
       - Asserts **5/5 goals SUCCEED** via WebSocket `nav.status == "SUCCEEDED"`.
       - Asserts non-empty `/plan` streamed over WebSocket during navigation.
       - Asserts true world position error against each target **`< 0.15 m`**!
       - Asserts **0 collisions** (`metrics.check_collisions(stage2_trajectory, meta, FOOTPRINT) == []`) across ALL 5 goals (including walls, 49 legs, 15 low floor cases, and all 3 moving humans!).
     - **E-Stop & Flight Snapshot Test**:
       - Sends a 6th goal, waits until robot starts moving (`nav.status == "NAVIGATING"`), sends `{"type": "estop", "engaged": true}` over WebSocket → asserts goal cancels/stops within `<= 2.0 s` and telemetry reports `estop == true`; disengages E-Stop.
       - Sends `{"type": "snapshot"}` over WebSocket → verifies flight-recorder snapshot file created on disk!
3. Clean teardown of Gazebo, Nav2, `slam_toolbox`, and `uvicorn`, verifying **zero stray processes** in WSL2.

---

## Hard Constraints

- **No subagents** inside Codex; execute directly in a single session.
- **Zero cheating**: Stage 2 navigation and Web backend may NEVER read `.meta.json` or Gazebo ground-truth poses (only `verify_e2e_m4.py` reads `.meta.json` for scoring!).
- **Preserve M2 & M3 100%**: After M4 edits, run `colcon test`, `pytest web/backend/test_backend.py`, `verify_fusion_m2.py 1 2 3`, and `verify_e2e_m4.py` — ALL MUST PASS!
- Do **NOT** connect to the real robot (`192.168.0.100`) or commit/push git changes; leave working tree ready for Architect audit & independent verification.
