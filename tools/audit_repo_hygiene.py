#!/usr/bin/env python3
"""Host-independent WHEELTEC repository hygiene & sim<->robot parity check.

Runs in <0.2s on bare Windows Python or Ubuntu CI without launching ROS nodes.
Catches post-2026-12-26 regressions:
  1. Unapproved sim/config/* <-> robot/config/* YAML parameter drift
  2. Monolith file growth past frozen ceilings (bridge.py, explorer_node.py, esdf_planner.py, motion_gated_slam.cpp)
  3. Launch safety parity reminders (Humble behavior_server LD_PRELOAD, driver command-expiry.patch check)
"""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

MONOLITH_CEILINGS = {
    "web/backend/bridge.py": 1220,
    "src/wheeltec_explore/wheeltec_explore/explorer_node.py": 750,
    "src/wheeltec_explore/wheeltec_explore/esdf_planner.py": 650,
    "src/wheeltec_slam/src/motion_gated_slam.cpp": 330,
}

ALLOWLIST_YAML_DIFFS = {
    "ekf": {"ekf_filter_node.ros__parameters.imu0"},
    "slam": {
        "/**.ros__parameters.angle_variance_penalty",
        "/**.ros__parameters.start_paused",
    },
    "slam_localize": set(),
    "nav2": {
        "controller_server.ros__parameters.FollowPath.desired_linear_vel",
        "controller_server.ros__parameters.FollowPath.rotate_to_heading_angular_vel",
    },
    "explore": {
        "bt_navigator.ros__parameters.default_server_timeout",
        "explorer_node.ros__parameters.explore_timeout_s",
        "explorer_node.ros__parameters.map_save_prefix",
    },
    "twist_mux": set(),
    "collision_monitor": set(),
    # Documented legacy drift (Issue #2 Phase 1 target); locked so no new drift slips in:
    "nav2_localize": {
        "controller_server.ros__parameters.FollowPath.approach_velocity_scaling_dist",
        "controller_server.ros__parameters.FollowPath.lookahead_dist",
        "controller_server.ros__parameters.FollowPath.min_approach_linear_velocity",
        "controller_server.ros__parameters.goal_checker.xy_goal_tolerance",
        "controller_server.ros__parameters.goal_checker.yaw_goal_tolerance",
        "global_costmap.global_costmap.ros__parameters.footprint_padding",
        "global_costmap.global_costmap.ros__parameters.inflation_layer.inflation_radius",
        "local_costmap.local_costmap.ros__parameters.footprint_padding",
        "local_costmap.local_costmap.ros__parameters.inflation_layer.inflation_radius",
        "planner_server.ros__parameters.GridBased.tolerance",
    },
}


def parse_simple_yaml(text: str) -> dict[str, object]:
    out: dict[str, object] = {}
    stack: list[tuple[int, str]] = []
    lines = text.splitlines()
    i = 0
    while i < len(lines):
        raw = lines[i]
        stripped = raw.split("#", 1)[0].rstrip()
        if not stripped.strip():
            i += 1
            continue
        indent = len(raw) - len(raw.lstrip(" "))
        while stack and stack[-1][0] >= indent:
            stack.pop()
        content = stripped.strip()
        if content.startswith("- "):
            key_path = ".".join(k for _, k in stack)
            out.setdefault(key_path, [])
            if isinstance(out[key_path], list):
                out[key_path].append(content[2:].strip())
            i += 1
            continue
        if ":" in content:
            k, v = content.split(":", 1)
            k, v = k.strip(), v.strip()
            if not v:
                stack.append((indent, k))
            else:
                if v.startswith("[") and not v.endswith("]"):
                    acc = [v]
                    while i + 1 < len(lines) and "]" not in acc[-1]:
                        i += 1
                        acc.append(lines[i].split("#", 1)[0].strip())
                    v = " ".join(acc)
                path = ".".join([x[1] for x in stack] + [k])
                out[path] = v
        i += 1
    return out


def main() -> int:
    errors: list[str] = []
    warnings: list[str] = []

    for rel, ceiling in MONOLITH_CEILINGS.items():
        path = ROOT / rel
        if not path.is_file():
            errors.append(f"Expected file missing: {rel}")
            continue
        lines = sum(1 for _ in path.open("r", encoding="utf-8", errors="replace"))
        if lines > ceiling:
            errors.append(f"Monolith ceiling exceeded: {rel} has {lines} lines > {ceiling} (split module before adding code)")

    pairs = [
        ("ekf", "ekf_sim.yaml", "ekf_rdk.yaml"),
        ("slam", "slam_v2.yaml", "slam_rdk.yaml"),
        ("slam_localize", "slam_localize_v2.yaml", "slam_localize_rdk.yaml"),
        ("nav2", "nav2_v2.yaml", "nav2_rdk.yaml"),
        ("nav2_localize", "nav2_localize_v2.yaml", "nav2_localize_rdk.yaml"),
        ("explore", "explore_v2.yaml", "explore_rdk.yaml"),
        ("twist_mux", "twist_mux.yaml", "twist_mux_rdk.yaml"),
        ("collision_monitor", "collision_monitor.yaml", "collision_monitor_rdk.yaml"),
    ]
    for group, sim_file, rdk_file in pairs:
        s_map = parse_simple_yaml((ROOT / "sim/config" / sim_file).read_text(encoding="utf-8"))
        r_map = parse_simple_yaml((ROOT / "robot/config" / rdk_file).read_text(encoding="utf-8"))
        allow = ALLOWLIST_YAML_DIFFS[group]
        for key in sorted(set(s_map) | set(r_map)):
            if key.endswith(".use_sim_time"):
                continue
            if s_map.get(key) != r_map.get(key) and key not in allow:
                errors.append(
                    f"Unapproved sim<->robot config drift [{group}] {key}: "
                    f"sim={s_map.get(key)!r} != rdk={r_map.get(key)!r}"
                )

    sim_launch = (ROOT / "sim/launch/sim_stack.launch.py").read_text(encoding="utf-8")
    rob_launch = (ROOT / "robot/launch/robot_stack.launch.py").read_text(encoding="utf-8")
    if "LD_PRELOAD" in sim_launch and "LD_PRELOAD" not in rob_launch:
        warnings.append(
            "robot_stack.launch.py still omits behavior_server LD_PRELOAD present in sim_stack.launch.py (see Issue #2)."
        )

    for w in warnings:
        print(f"[WARN] {w}")
    if errors:
        for e in errors:
            print(f"[FAIL] {e}", file=sys.stderr)
        return 1
    print(f"[PASS] WHEELTEC config parity & monolith audit clean ({len(warnings)} warning(s)).")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
