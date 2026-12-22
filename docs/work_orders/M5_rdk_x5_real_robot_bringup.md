# Work Order M5: RDK X5 Real Robot Bringup, BPU Person Bridge & Zero-Agent Web Control (`robot/` + `sim/run_sim_ui.sh`)

**Owner**: Builder (GPT 6.3 Astra via Codex, single-session / no subagents)  
**Reviewer / Gatekeeper**: Architect (Antigravity)  
**Branch**: `refactor/v2-clean`  
**Repo Root (Windows)**: `D:\虚拟c盘\WHEELTEC` (WSL2 path: `/mnt/d/虚拟c盘/WHEELTEC`)  
**CRITICAL SAFETY RULE**: Do **NOT** SSH to `192.168.0.100`, do **NOT** touch any real hardware, and do **NOT** emit non-localhost ROS traffic (`ROS_LOCALHOST_ONLY=1` for all WSL2 tests). Build and unit-test everything cleanly offline in WSL2/Windows!

---

## Objective

Deliver the complete, production-ready **RDK X5 real-robot deployment package (`robot/`)** plus **zero-Agent in-browser Stage 1 ↔ Stage 2 workflow** and **higher default robot speed**, while keeping 100% Sim-to-Real parity with verified M1–M4:

1. **Higher Responsive Default Speed (Sim + Real + Web Teleop)**:
   - Raise Nav2 `FollowPath` default cruising speed in `robot/config/{nav2_rdk,explore_rdk,nav2_localize_rdk}.yaml` AND `sim/config/{explore_v2,nav2_localize_v2}.yaml` to `desired_linear_vel: 0.45`, `rotate_to_heading_angular_vel: 1.20`, `max_angular_accel: 3.5` (keep `nav2_v2.yaml` base clean too, e.g. `0.38` / `1.0`).
   - Raise Web UI teleop clamp in `web/backend/bridge.py` to `|vx| <= 0.65 m/s`, `|wz| <= 1.50 rad/s`, and raise default WASD speed in `web/frontend/src/App.jsx` to `0.45 m/s` / `1.20 rad/s` (plus a compact `Fast 0.45` / `Slow 0.25` toggle in the Teleop panel).
2. **Zero-Agent In-Browser Stage 1 ↔ Stage 2 Mode Switcher (`web/backend/bridge.py` + `web/frontend/src/App.jsx`)**:
   - Add an optional `--stack-cmd` CLI argument to `web/backend/bridge.py` (default `None`, preserving 100% existing standalone behavior for `verify_e2e_m4.py` and existing tests!).
   - When `--stack-cmd <template>` is configured (e.g. a launcher script receiving `<mode> <map_prefix>`), `bridge.py` manages the ROS stack subprocess cleanly (in its own process group, `SIGINT -> SIGTERM -> SIGKILL` on switch or shutdown) and exposes:
     - `POST /api/mode` (`{"mode": "mapping" | "localization", "map_name": "<optional>"}`) and WS command `{"type": "switch_mode", "mode": ..., "map_name": ...}`.
     - Validates `map_name` (safe basename only, no path traversal, `<map_dir>/<map_name>.yaml` + `.pgm` must exist for `localization`).
     - Rejects mode switch cleanly when `--stack-cmd` is not enabled or `estop` is engaged (or disengages/cancels active goal safely first).
     - Exposes `"can_switch_mode": bool` and `"active_map": str | None` in `/api/health` and WS telemetry so the frontend shows one-click **Stage 1: Auto-Map** and **Stage 2: Navigate (pick saved map)** controls whenever running in managed mode (`sim/run_sim_ui.sh` and `robot/run_robot_ui.sh`)!
   - Update `web/frontend/src/App.jsx` (and rebuild `web/frontend/dist/` cleanly on Windows with `npm run build`):
     - Show clear bilingual/clean labels, **Switch to Mapping (Stage 1)** button, and for each map in Map Library a one-click **Navigate this map (Stage 2)** button when `t.can_switch_mode` is true.
     - Add unit tests in `web/backend/test_backend.py` verifying `switch_mode` validation (path traversal rejection, missing map rejection, valid subprocess restart & clean termination, and updated teleop clamp `0.65 / 1.50`).
3. **RDK X5 BPU Dynamic Person Bridge (`robot/scripts/bpu_person_bridge.py` + unit tests)**:
   - Bridges D-Robotics TROS BPU `ai_msgs/msg/PerceptionTargets` (e.g., `/hobot_mono2d_body_detection` or YOLOv8 `/hobot_dnn_detection`) + Astra Pro aligned depth `/camera/depth/image_raw` (`16UC1` mm) into our exact Sim-to-Real contract topic `/perception/person_boxes` (`std_msgs/msg/String` JSON: `{"stamp": float, "frame_id": "camera_depth_optical_frame", "boxes": [{"u1":int,"v1":int,"u2":int,"v2":int,"score":float,"depth_m":float}]}`).
   - Pure-NumPy core function `targets_to_boxes(targets, depth_mm, rgb_size, min_score=0.45, pad_px=6)` separated from ROS glue so it is 100% unit-testable offline in WSL2 (without needing `ai_msgs` installed!):
     - Filters `type in ("body", "person")` with `confidence >= min_score`.
     - Scales RGB bbox (`640×480` or source image size) cleanly into depth image dimensions (`320×240`), clips to bounds, expands slightly by `pad_px` to cover limbs/shoulders.
     - Computes robust median depth in `[0.55 m, 4.50 m]` from valid non-zero depth pixels inside the inner 50% core of the bbox (rejects background wall bleed-through!).
   - Graceful ROS 2 fallback: imports `ai_msgs.msg.PerceptionTargets` lazily at runtime; if unavailable or `bpu_topic` is silent, logs once clearly without crashing.
   - Unit tests in `robot/tests/test_robot_configs.py` covering `targets_to_boxes` (scaling, filtering, median depth ignoring zeros/background, edge clipping), YAML validity & `use_sim_time: false` parity across all `robot/config/*.yaml`, and `robot_stack.launch.py` syntax/structure check!
4. **RDK X5 Real-Robot Configs (`robot/config/`)**:
   Mirror our verified M1–M4 configs with `use_sim_time: false` and exact hardware values from `docs/robot_inventory.md`:
   - `robot/config/ekf_rdk.yaml` (30 Hz, `odom0: /odom` with `vx, vy` ONLY and `yaw_vel: false`; `imu0: /imu/data_raw` with `yaw: true, yaw_vel: true`; `odom_frame: odom_combined`, `base_link_frame: base_footprint`).
   - `robot/config/slam_rdk.yaml` (`motion_gated_slam` on `/scan_static`).
   - `robot/config/slam_localize_rdk.yaml` (`localization_slam_toolbox_node` on `/scan_static`).
   - `robot/config/nav2_rdk.yaml` (exact `mini_4wd` footprint `[[-0.150,-0.118],[-0.150,0.119],[0.146,0.119],[0.146,-0.118]]`, STVL `clearing: false` on `/fusion/obstacle_points`, `always_send_full_costmap: false`, `RotationShimController` + `RegulatedPurePursuitController`).
   - `robot/config/nav2_localize_rdk.yaml` (Stage 2 `local_costmap` static+obstacle+STVL + `global_costmap` static+obstacle+`/fusion/static_points` STVL + `SmacPlanner2D`, responsive default speed `0.45 m/s` / `1.20 rad/s`).
   - `robot/config/nav2_bt_stage2.xml` (safe Wait + 2 Hz replan BT, zero blind BackUp/Spin).
   - `robot/config/explore_rdk.yaml` (`autostart: false`, `auto_save: true`, `map_save_prefix: /home/wheeltec/maps/lab_map`, responsive speed `0.45 m/s` / `1.20 rad/s`).
   - `robot/config/twist_mux_rdk.yaml` & `robot/config/collision_monitor_rdk.yaml`.
5. **RDK X5 Launch, Scripts, Systemd Service & Sim GUI Launcher**:
   - `robot/launch/robot_stack.launch.py`:
     - Args: `mode:=mapping|localization`, `map_file:=/home/wheeltec/maps/lab_map`, `enable_hardware:=true`, `enable_bpu:=true`, `explore_autostart:=false`.
     - When `enable_hardware:=true`: includes vendor `turn_on_wheeltec_robot` (`base_serial.launch.py`, `robot_mode_description.launch.py`, `wheeltec_lidar.launch.py`), launches `robot_localization` (`ekf_rdk.yaml`), and launches `astra_camera` `astra_pro.launch.xml` with USB 2.0-safe args (`depth_width:=320`, `depth_height:=240`, `depth_fps:=15`, `color_width:=640`, `color_height:=480`, `color_fps:=15`, `uvc_camera_format:=mjpeg`, `uvc_product_id:=0x0501`, `enable_ir:=false`, `enable_point_cloud:=false`).
     - When `enable_bpu:=true`: includes `/opt/tros/humble/share/mono2d_body_detection/launch/mono2d_body_detection_without_camera.launch.py` (with image topic `/camera/color/image_raw`) + launches `robot/scripts/bpu_person_bridge.py`.
     - Launches `perception_container` (`wheeltec_fusion`), `motion_gated_slam` or `localization_slam_toolbox_node`, `nav2_container` (`component_container_isolated`), `twist_mux`, `collision_monitor`, and `explorer_node` (in mapping mode).
   - `robot/run_robot_ui.sh` & `robot/scripts/stack_runner.sh`:
     - Clean entrypoint invoked by `systemd` or terminal: launches `web/backend/bridge.py --host 0.0.0.0 --port 8080 --mode mapping --map-dir /home/wheeltec/maps --stack-cmd "/home/wheeltec/WHEELTEC/robot/scripts/stack_runner.sh"` so users simply connect to the car's Wi-Fi hotspot and open `http://<robot-ip>:8080` with ZERO SSH and ZERO Agent!
   - `robot/systemd/wheeltec-web.service`: minimal, clean systemd unit (`Restart=on-failure`, `User=wheeltec`).
   - `robot/deploy_rdk.sh`: clean one-click deployment & pre-flight check script (syncs repo, installs `ros-humble-twist-mux` + `ros-humble-spatio-temporal-voxel-layer` + python web deps, builds `wheeltec_slam`/`wheeltec_fusion`/`wheeltec_explore`, installs optional systemd service, verifies `/dev/wheeltec_lidar`, `/dev/wheeltec_controller`, `/dev/astra_pro`, USB bus warning). Supports `--check-only` read-only preflight mode.
   - `sim/run_sim_ui.sh` & `sim/scripts/sim_stack_runner.sh`:
     - One-command WSL2 launcher (`bash sim/run_sim_ui.sh [tier4_extreme_lab] [gui=true|false]`) that opens Gazebo Fortress 3D GUI (`gui:=true`) AND starts `web/backend/bridge.py --host 0.0.0.0 --port 8080 --use-sim-time --map-dir /tmp/wheeltec_sim_maps --stack-cmd ...` so the user sees the 3D simulation window AND controls Stage 1 auto-mapping + Stage 2 click-to-navigate from `http://localhost:8080` in their Windows browser!

---

## Hard Constraints

- **No subagents** inside Codex; execute directly in a single session.
- **NEVER** SSH to `192.168.0.100` or touch real hardware.
- **Zero 6.2Sol bloat** — keep every file crisp, modular, and readable.
- After edits, verify in WSL2 (`export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`, `ROS_LOCALHOST_ONLY=1`):
  1. `colcon test --base-paths /mnt/d/虚拟c盘/WHEELTEC/src --packages-select wheeltec_explore wheeltec_fusion wheeltec_slam` (all PASS)
  2. `python3 -m pytest web/backend/test_backend.py robot/tests/test_robot_configs.py -v` (all PASS)
  3. Rebuild `web/frontend/dist/` on Windows (`npm run build`) with 0 errors.
- Do NOT commit or push git; leave working tree clean for Architect audit & final E2E verification.
