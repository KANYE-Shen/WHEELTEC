#!/usr/bin/env bash
set -eo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MAP_DIR="${MAP_DIR:-$HOME/maps}"
PORT="${PORT:-8080}"
source "$REPO_DIR/robot/scripts/ros_env.sh"
claim_runtime web
mkdir -p "$MAP_DIR"

# Retain the last 12 managed sessions only. Never prune ~/.ros or caller-supplied logs.
if [ -z "${ROS_LOG_DIR:-}" ]; then
  logs="$ROBOT_WS/ros-logs"
  mkdir -p "$logs"
  ROS_LOG_DIR=$(mktemp -d "$logs/session.XXXXXXXX")
  export ROS_LOG_DIR
  find "$logs" -mindepth 1 -maxdepth 1 -type d -name 'session.????????' ! -samefile "$ROS_LOG_DIR" -printf '%T@ %p\0' \
    | sort -zrn | tail -z -n +12 | cut -zd' ' -f2- | xargs -0r rm -rf --
fi

exec python3 "$REPO_DIR/web/backend/bridge.py" \
  --host 0.0.0.0 \
  --port "$PORT" \
  --mode mapping \
  --require-posegraph \
  --map-dir "$MAP_DIR" \
  --compressed-camera \
  --stack-cmd "\"$REPO_DIR/robot/scripts/stack_runner.sh\""
