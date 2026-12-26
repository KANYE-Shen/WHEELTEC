# Sourced by both RDK launchers. A vendor overlay may reset ROS_LOCALHOST_ONLY.
ROBOT_WS="${ROBOT_WS:-$HOME/wheeltec_v2_ws}"
source /opt/ros/humble/setup.bash
[ -f /opt/tros/humble/setup.bash ] && source /opt/tros/humble/setup.bash
[ -f "$HOME/wheeltec_ros2/install/setup.bash" ] && source "$HOME/wheeltec_ros2/install/setup.bash"
[ -f "$ROBOT_WS/install/setup.bash" ] && source "$ROBOT_WS/install/setup.bash"
export ROS_LOCALHOST_ONLY="${WHEELTEC_LOCALHOST_ONLY:-1}"

# One owner per role. exec keeps the descriptor; a crash releases the lock.
claim_runtime() {
  mkdir -p "$ROBOT_WS"
  exec 9>"$ROBOT_WS/$1.lock"
  flock -n 9 || { echo "WHEELTEC $1 already running; stop its owner before restarting." >&2; exit 1; }
}
