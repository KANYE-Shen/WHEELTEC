#!/usr/bin/env bash
set -eo pipefail

MODE="${1:-mapping}"
MAP_PREFIX="${2:-/home/wheeltec/maps/lab_map}"

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source "$REPO_DIR/robot/scripts/ros_env.sh"
claim_runtime stack

# Refuse a conflicting manual session instead of killing it by process name.
if [ "${ENABLE_HARDWARE:-true}" = true ] && command -v fuser >/dev/null; then
  for dev in /dev/wheeltec_controller /dev/wheeltec_lidar /dev/astra_pro /dev/astrauvc; do
    if [ -e "$dev" ] && fuser -s "$dev"; then
      echo "$dev is in use; stop its owner before launching WHEELTEC." >&2
      exit 1
    fi
  done
fi

mkdir -p "$(dirname "$MAP_PREFIX")"

exec ros2 launch "$REPO_DIR/robot/launch/robot_stack.launch.py" \
  "mode:=$MODE" \
  "map_file:=$MAP_PREFIX" \
  "enable_hardware:=${ENABLE_HARDWARE:-true}" \
  "enable_bpu:=${ENABLE_BPU:-true}" \
  "explore_autostart:=${EXPLORE_AUTOSTART:-false}"
