#!/usr/bin/env bash
set -eo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MAP_DIR="${MAP_DIR:-$HOME/maps}"
PORT="${PORT:-8080}"
ROBOT_WS="${ROBOT_WS:-$HOME/wheeltec_v2_ws}"

mkdir -p "$MAP_DIR"

# Full cold-start self-heal: clear ALL old vendor/stack/bridge processes and stale FastDDS SHM locks
pkill -f "turn_on_wheeltec_robot|wheeltec_robot_node|wheeltec_lidar|wheeltec_camera|usb_cam_node_exe|robot_state_publisher|joint_state_publisher|static_transform_publisher|ekf_node|republish_color_compressed|republish_depth_compressed|image_transport/republish|lslidar_driver_node|astra_camera_node|web/backend/bridge\.py|robot_stack\.launch\.py|motion_gated_slam|localization_slam_toolbox_node|perception_container|nav2_container|component_container|collision_monitor|explorer_node|bpu_person_bridge|mono2d_body_detection|hobot_codec|twist_mux" 2>/dev/null || true
sleep 1
rm -f /dev/shm/fastrtps* /dev/shm/sem.fastrtps* 2>/dev/null || true

if [ -d "$HOME/.ros/log" ]; then
  ls -1dt "$HOME/.ros/log"/* 2>/dev/null | tail -n +13 | xargs -r rm -rf -- 2>/dev/null || true
fi

source /opt/ros/humble/setup.bash
[ -f /opt/tros/humble/setup.bash ] && source /opt/tros/humble/setup.bash
[ -f "$HOME/wheeltec_ros2/install/setup.bash" ] && source "$HOME/wheeltec_ros2/install/setup.bash"
[ -f "$ROBOT_WS/install/setup.bash" ] && source "$ROBOT_WS/install/setup.bash"

export ROS_LOCALHOST_ONLY="${WHEELTEC_LOCALHOST_ONLY:-1}"

exec python3 "$REPO_DIR/web/backend/bridge.py" \
  --host 0.0.0.0 \
  --port "$PORT" \
  --mode mapping \
  --map-dir "$MAP_DIR" \
  --compressed-camera \
  --stack-cmd "$REPO_DIR/robot/scripts/stack_runner.sh"
