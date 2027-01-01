# WHEELTEC v2 engineering rules

Work from `main` in an isolated checkout. [Architecture](ARCHITECTURE.md) defines current interfaces and [the workflow](docs/DEVELOPER_WORKFLOW.md) gives executable checks. The [retrospective](docs/HISTORY.md) explains the failures behind these rules.

## Before changing a behavior

- Read the owning launch file, overlays, callers and relevant tests. Record the failing case first. Pair the fix with a test that fails on the old behavior; include the inverse case (e.g. wait for a live person **and** reopen after expiry). Keep the original threshold and the negative result.
- Do not mix a new recovery algorithm, safety margin changes and unrelated UI or deployment changes in one comparison. Hold the world, spawn, seed, noise, clock and scoring code constant. Record the revision, sample count, units, hardware and stop reason. Do not infer system speedup from one kernel, workstation latency or compressed frame.
- `docs/work_orders/M1…M5` are historical specifications, not standing execution or deployment instructions. Follow an explicitly active work order for its scope without weakening acceptance criteria. Do not restore an old branch, deploy, restart services, change a board clock or move hardware based on a historical instruction. Require separate operator authorization for board work and motion.

## Architecture and safety boundaries

- Prefer ROS 2 Humble, Nav2, vendor drivers, `robot_localization`, `slam_toolbox`, `twist_mux`, `nav2_collision_monitor` and STVL. Keep the offline fallback narrow; no new custom velocity relays, PID scanners, hardcoded trial directories or paper approval layers.
- Velocity: lock `e_stop` > teleop > navigation → mux → collision monitor → base. A release is not a new command. Discard buffered commands across a stop. Test both native configuration and missing dependencies. Verify the running driver has the 0.3 s command-expiry patch before any hardware motion; its presence in Git proves no such thing.
- Preserve `mini_4wd` geometry: skid steer, `vy=0`, in-place rotation, footprint `[[-0.150,-0.118],[-0.150,0.119],[0.146,0.119],[0.146,-0.118]]` m. TF frames and offsets are in the [hardware inventory](docs/robot_inventory.md). EKF at 30 Hz uses IMU yaw and yaw rate. N10Plus: 10 Hz, 540 beams, blind sector 150–180°. Astra: 320×240 depth in mm, 58.4° × 45.5°, near blind zone <0.60 m; design range 0.60–3.00 m. Never ray-clear depth obstacles inside 0.65 m.
- Keep common topic names, types, frames and units aligned in simulation and on the board. Test intentional differences: ROS clock vs wall clock, simulation 15 Hz vs requested hardware 30 Hz, raw vs compressed preview, BPU on/off/absent, STVL/mux present or absent, cold standby vs warm restart. Use Fortress `--render-engine ogre` on WSL2. Simulator truth belongs only to emulation and scoring, never to the planner, fusion decisions or navigation.
- Never turn an unknown or occupied cell into free space to recover. Only relax costs synthesized by the current policy. Track live detections separately from historical corridors. Preserve fresh source timestamps and the bounded SLAM queue; do not restamp stale sensor data.
- Test forward turns, in-place spins and reverse recovery separately near low obstacles. A clear rear scan, an accepted costmap clear or high final map recall cannot establish clearance along the swept footprint. Record the last valid observation, map updates and motion before each overlap. Keep the timestamped trajectory; consecutive samples are not independent incidents.

## Ownership and performance

- Retain the Cortex-A55 target (>300% speedup) as a goal. Specify the workload, baseline, hardware, metric and ratio before comparing. Report elapsed time and throughput separately; never substitute simulation RTF or a single query for a board benchmark.
- Apply the ROS locality policy **after** sourcing all overlays. One owner per workspace and role. Signal only the process group started by the bridge or the specifically managed service. If processes or devices are still busy, stop and report the owner conflict. No global process kills, shared-memory or global log deletion, or silent sudoers changes.
- Keep C++ components composed where QoS permits, `always_send_full_costmap: false`, and the Python grid/image paths vectorized with NumPy/OpenCV. No Python per-cell/pixel loops, `tuple(grid.data)` or repeated JSON maps. Send one binary PNG per revision. Keep graph discovery out of high-frequency callbacks; subscribe once, gate expensive work by demand.
- Distinguish a connected WebSocket, fresh telemetry, a ready action interface, an accepted command and its effect. Apply destructive display changes only after confirmation. A failed reset keeps the displayed evidence; a late PNG cannot restore an obsolete map.

## Evidence required for the claim

- Keep commits single-concern and commit as `Kanye Shen <189834982+KANYE-Shen@users.noreply.github.com>`. Do not grow monoliths (`web/backend/bridge.py`, `esdf_planner.py`, `explorer_node.py`, `motion_gated_slam.cpp`) past the ceilings enforced by `python3 tools/audit_repo_hygiene.py`; extract focused modules first, and keep `sim/config/*` ↔ `robot/config/*` aligned except for explicitly allowlisted hardware differences.
- Run `python3 tools/audit_repo_hygiene.py`, `bash tools/check.sh` in a clean Humble shell, and `npm ci && npm test && npm run build` in `web/frontend`. Commit the rebuilt `dist/` with its source. No discovered packages, empty test reports or stale results are not passes. Keep CI read-only and hardware-free.
- For mapping/navigation behavior, use the [Gazebo gates](ARCHITECTURE.md#gates). Separate status, reason, non-empty saves, map quality, cold reload, five goals, E-stop and teardown. Keep the original map and goals. Report both map TF and simulator world errors at completion. A rerun on another map is a different experiment.
- `COMPLETED`, zero contacts in a stationary run, a green offline check or a simulated goal cannot release hardware. Keep failed stages visible and distinguish blocked downstream stages from executed failures.
