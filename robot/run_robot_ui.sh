#!/usr/bin/env bash
set -eo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MAP_DIR="${MAP_DIR:-$HOME/maps}"
PORT="${PORT:-8080}"
ROBOT_WS="${ROBOT_WS:-$HOME/wheeltec_v2_ws}"

mkdir -p "$MAP_DIR"

source /opt/ros/humble/setup.bash
[ -f /opt/tros/humble/setup.bash ] && source /opt/tros/humble/setup.bash
[ -f "$HOME/wheeltec_ros2/install/setup.bash" ] && source "$HOME/wheeltec_ros2/install/setup.bash"
[ -f "$ROBOT_WS/install/setup.bash" ] && source "$ROBOT_WS/install/setup.bash"

exec python3 "$REPO_DIR/web/backend/bridge.py" \
  --host 0.0.0.0 \
  --port "$PORT" \
  --mode mapping \
  --map-dir "$MAP_DIR" \
  --stack-cmd "$REPO_DIR/robot/scripts/stack_runner.sh"
