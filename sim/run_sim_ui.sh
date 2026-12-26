#!/usr/bin/env bash
set -eo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export SIM_TIER="${1:-tier4_extreme_lab}"
export SIM_GUI="${2:-true}"
export SIM_MAP_DIR="${SIM_MAP_DIR:-/tmp/wheeltec_sim_maps}"
PORT="${PORT:-8080}"
SIM_WS="${SIM_WS:-/home/wheeltec/wheeltec_sim_ws}"

mkdir -p "$SIM_MAP_DIR"

source /opt/ros/humble/setup.bash
if [ -f "$SIM_WS/install/setup.bash" ]; then
  source "$SIM_WS/install/setup.bash"
fi

export ROS_LOCALHOST_ONLY=1
export IGN_IP=127.0.0.1

echo "================================================================"
echo "  WHEELTEC Simulation + Web Console"
echo "  Tier:     $SIM_TIER  (Gazebo 3D GUI: $SIM_GUI)"
echo "  Map dir:  $SIM_MAP_DIR"
echo "  Web UI:   http://localhost:$PORT"
echo "  Stage 1:  点击「开始全自动建图」 in browser -> saves lab_map"
echo "  Stage 2:  点击 lab_map 旁的「载入并导航」→ 点选或拖动目标"
echo "================================================================"

exec python3 "$REPO_DIR/web/backend/bridge.py" \
  --host 0.0.0.0 \
  --port "$PORT" \
  --mode mapping \
  --require-posegraph \
  --map-dir "$SIM_MAP_DIR" \
  --use-sim-time \
  --stack-cmd "\"$REPO_DIR/sim/scripts/sim_stack_runner.sh\""
