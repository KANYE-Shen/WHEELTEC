#!/usr/bin/env bash
set -eo pipefail

MODE="${1:-mapping}"
MAP_PREFIX="${2:-/home/wheeltec/maps/lab_map}"

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
ROBOT_WS="${ROBOT_WS:-$HOME/wheeltec_v2_ws}"

source /opt/ros/humble/setup.bash
[ -f /opt/tros/humble/setup.bash ] && source /opt/tros/humble/setup.bash
[ -f "$HOME/wheeltec_ros2/install/setup.bash" ] && source "$HOME/wheeltec_ros2/install/setup.bash"
[ -f "$ROBOT_WS/install/setup.bash" ] && source "$ROBOT_WS/install/setup.bash"

mkdir -p "$(dirname "$MAP_PREFIX")"

exec ros2 launch "$REPO_DIR/robot/launch/robot_stack.launch.py" \
  "mode:=$MODE" \
  "map_file:=$MAP_PREFIX" \
  "enable_hardware:=${ENABLE_HARDWARE:-true}" \
  "enable_bpu:=${ENABLE_BPU:-true}" \
  "explore_autostart:=${EXPLORE_AUTOSTART:-false}"
