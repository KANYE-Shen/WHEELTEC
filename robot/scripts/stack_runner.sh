#!/usr/bin/env bash
set -eo pipefail

MODE="${1:-mapping}"
MAP_PREFIX="${2:-/home/wheeltec/maps/lab_map}"

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
ROBOT_WS="${ROBOT_WS:-$HOME/wheeltec_v2_ws}"

# Reap any orphaned stack/vendor child nodes from previous runs (never touch bridge.py)
pkill -f "turn_on_wheeltec_robot|wheeltec_robot_node|wheeltec_lidar|wheeltec_camera|usb_cam_node_exe|robot_state_publisher|joint_state_publisher|static_transform_publisher|ekf_node|republish_color_compressed|republish_depth_compressed|image_transport/republish|lslidar_driver_node|astra_camera_node|robot_stack\.launch\.py|motion_gated_slam|localization_slam_toolbox_node|perception_container|nav2_container|component_container|collision_monitor|explorer_node|bpu_person_bridge|mono2d_body_detection|hobot_codec|twist_mux" 2>/dev/null || true
sleep 0.5

# Cap ~/.ros/log to newest 12 entries so the 12 GB SD card never fills up
if [ -d "$HOME/.ros/log" ]; then
  ls -1dt "$HOME/.ros/log"/* 2>/dev/null | tail -n +13 | xargs -r rm -rf -- 2>/dev/null || true
fi

source /opt/ros/humble/setup.bash
[ -f /opt/tros/humble/setup.bash ] && source /opt/tros/humble/setup.bash
[ -f "$HOME/wheeltec_ros2/install/setup.bash" ] && source "$HOME/wheeltec_ros2/install/setup.bash"
[ -f "$ROBOT_WS/install/setup.bash" ] && source "$ROBOT_WS/install/setup.bash"

export ROS_LOCALHOST_ONLY="${WHEELTEC_LOCALHOST_ONLY:-1}"

mkdir -p "$(dirname "$MAP_PREFIX")"

exec ros2 launch "$REPO_DIR/robot/launch/robot_stack.launch.py" \
  "mode:=$MODE" \
  "map_file:=$MAP_PREFIX" \
  "enable_hardware:=${ENABLE_HARDWARE:-true}" \
  "enable_bpu:=${ENABLE_BPU:-true}" \
  "explore_autostart:=${EXPLORE_AUTOSTART:-false}"
