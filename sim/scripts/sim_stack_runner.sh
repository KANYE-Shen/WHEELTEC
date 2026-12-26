#!/usr/bin/env bash
set -eo pipefail

MODE="${1:-mapping}"
MAP_PREFIX="${2:-}"

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SIM_TIER="${SIM_TIER:-tier4_extreme_lab}"
SIM_GUI="${SIM_GUI:-true}"
SIM_MAP_DIR="${SIM_MAP_DIR:-/tmp/wheeltec_sim_maps}"
SIM_WS="${SIM_WS:-/home/wheeltec/wheeltec_sim_ws}"
# Default 0.0 pitch error in interactive UI keeps server on 16-thread AVX2 llvmpipe (1.0x RTF)
# instead of single-threaded softpipe; set SIM_PITCH_ERR=1.5 to stress-test uncalibrated camera tilt.
SIM_PITCH_ERR="${SIM_PITCH_ERR:-0.0}"

mkdir -p "$SIM_MAP_DIR"

source /opt/ros/humble/setup.bash
if [ -f "$SIM_WS/install/setup.bash" ]; then
  source "$SIM_WS/install/setup.bash"
fi

export ROS_LOCALHOST_ONLY=1
export IGN_IP=127.0.0.1

if [ "$MODE" = "mapping" ]; then
  exec ros2 launch "$REPO_DIR/sim/launch/sim_stack.launch.py" \
    "tier:=$SIM_TIER" \
    "gui:=$SIM_GUI" \
    mode:=mapping \
    explore:=true \
    explore_autostart:=false \
    "map_save_prefix:=$SIM_MAP_DIR/lab_map" \
    explore_timeout_s:=300.0 \
    "camera_pitch_error_deg:=$SIM_PITCH_ERR" \
    skid_noise:=1.0 \
    dropout:=auto
elif [ "$MODE" = "localization" ]; then
  if [ -z "$MAP_PREFIX" ]; then
    echo "ERROR: localization mode requires a map prefix argument" >&2
    exit 2
  fi
  exec ros2 launch "$REPO_DIR/sim/launch/sim_stack.launch.py" \
    "tier:=$SIM_TIER" \
    "gui:=$SIM_GUI" \
    mode:=localization \
    "map_file:=$MAP_PREFIX" \
    "camera_pitch_error_deg:=$SIM_PITCH_ERR" \
    skid_noise:=1.0 \
    dropout:=auto
else
  echo "ERROR: unknown mode '$MODE' (expected mapping or localization)" >&2
  exit 2
fi
