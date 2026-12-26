#!/usr/bin/env bash
set -eo pipefail

# One-click RDK X5 setup & read-only preflight check.
# Usage:
#   bash robot/deploy_rdk.sh --check-only       # Read-only device links, process hints and disk
#   bash robot/deploy_rdk.sh                    # Install deps + build C++/Python packages
#   bash robot/deploy_rdk.sh --install-service         # Enable root systemd service on boot (needs sudo)
#   bash robot/deploy_rdk.sh --install-user-autostart  # User autostart; online package install still uses sudo

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ROBOT_WS="${ROBOT_WS:-$HOME/wheeltec_v2_ws}"
CHECK_ONLY=false
INSTALL_SERVICE=false
INSTALL_USER_AUTOSTART=false

for arg in "$@"; do
  case "$arg" in
    --check-only) CHECK_ONLY=true ;;
    --install-service) INSTALL_SERVICE=true ;;
    --install-user-autostart) INSTALL_USER_AUTOSTART=true ;;
    *) echo "Unknown argument: $arg" >&2; exit 2 ;;
  esac
done

echo "=== 1. Hardware, USB & Active Process Check ==="
for dev in /dev/wheeltec_controller /dev/wheeltec_lidar /dev/astra_pro /dev/astrauvc; do
  if [ -e "$dev" ]; then
    echo "  [OK]   $dev -> $(readlink -f "$dev")"
  else
    echo "  [WARN] $dev not found"
  fi
done
if command -v lsusb >/dev/null 2>&1; then
  BUS1_COUNT=$(lsusb | grep -c "Bus 001" || true)
  echo "  [INFO] USB Bus 001 device count: $BUS1_COUNT (Astra requested: 320x240 depth + 640x480 MJPEG at 30 Hz)"
fi
ACTIVE_ROS=$(pgrep -af "turn_on_wheeltec|lslidar|astra_camera|usb_cam_node_exe|slam_toolbox|motion_gated_slam|nav2|robot_stack.launch.py|component_container|bridge\.py" | grep -v "deploy_rdk\.sh" || true)
if [ -n "$ACTIVE_ROS" ]; then
  echo "  [WARN] Possible ROS/driver conflicts (process names only):"
  echo "$ACTIVE_ROS" | sed 's/^/         /'
  echo "         (Check the owner; stop only the managed user or system service before manual launch)"
else
  echo "  [OK]   No matching ROS/driver processes found"
fi
echo "  [INFO] Rootfs free space: $(df -h / | awk 'NR==2{print $4}')"

if [ "$CHECK_ONLY" = true ]; then
  echo "=== Check-only mode complete (no changes made) ==="
  exit 0
fi

if [ "$INSTALL_SERVICE" = true ] && [ "$INSTALL_USER_AUTOSTART" = true ]; then
  echo "Choose one service scope, not both." >&2
  exit 2
fi

if [ "$INSTALL_SERVICE" = true ]; then
  sudo -v
fi

if [ -z "$ACTIVE_ROS" ] && [ "$(date -u +%Y)" -lt 2025 ] && [ -f "$REPO_DIR/.sync_utc_time" ]; then
  SYNC_UTC="$(cat "$REPO_DIR/.sync_utc_time")"
  echo "=== 1b. Syncing Board Clock (RTC was $(date +%Y), setting to $SYNC_UTC UTC) ==="
  sudo -n date -u -s "$SYNC_UTC" || echo "  [WARN] Clock unchanged; use browser time on port 8080"
fi

echo "=== 2. Checking Network & Dependencies ==="
if timeout 3 bash -c "</dev/tcp/mirrors.ustc.edu.cn/80" 2>/dev/null; then
  echo "  [ONLINE] Internet reachable — installing optional apt & pip packages..."
  sudo apt-get -o DPkg::Lock::Timeout=60 update -y
  sudo apt-get -o DPkg::Lock::Timeout=60 install -y \
    ros-humble-twist-mux \
    ros-humble-spatio-temporal-voxel-layer \
    python3-pip python3-uvicorn python3-websockets python3-starlette
  python3 -m pip install --user -r "$REPO_DIR/web/backend/requirements.txt"
else
  echo "  [OFFLINE] Mirror unreachable — skip apt-get; installed packages determine the launch fallback"
  if [ -d "$REPO_DIR/robot/offline_py" ]; then
    mkdir -p "$HOME/.local/lib/python3.10/site-packages"
    cp -rn "$REPO_DIR/robot/offline_py/"* "$HOME/.local/lib/python3.10/site-packages/" 2>/dev/null || true
  fi
  python3 -c "import fastapi, uvicorn, websockets, starlette; print('  [OK] Python web stack ready offline')"
fi

echo "=== 3. Building WHEELTEC v2 Workspace ($ROBOT_WS) ==="
mkdir -p "$ROBOT_WS" "$HOME/maps"
source /opt/ros/humble/setup.bash
[ -f /opt/tros/humble/setup.bash ] && source /opt/tros/humble/setup.bash
[ -f "$HOME/wheeltec_ros2/install/setup.bash" ] && source "$HOME/wheeltec_ros2/install/setup.bash"
cd "$ROBOT_WS"
colcon build --base-paths "$REPO_DIR/src" --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

chmod +x "$REPO_DIR/robot/run_robot_ui.sh" \
         "$REPO_DIR/robot/scripts/stack_runner.sh" \
         "$REPO_DIR/robot/scripts/bpu_person_bridge.py"

if [ ! -f "$REPO_DIR/web/frontend/dist/index.html" ]; then
  echo "  [WARN] web/frontend/dist/index.html missing — run 'npm install && npm run build' in web/frontend first."
fi

if [ "$INSTALL_SERVICE" = true ]; then
  echo "=== 4. Replacing the managed wheeltec-web.service only ==="
  sudo systemctl stop wheeltec-web.service 2>/dev/null || true
  sed "s|/home/wheeltec/WHEELTEC|$REPO_DIR|g" "$REPO_DIR/robot/systemd/wheeltec-web.service" \
    | sudo tee /etc/systemd/system/wheeltec-web.service >/dev/null
  sudo systemctl daemon-reload
  sudo systemctl enable --now wheeltec-web.service
  echo "  [OK] wheeltec-web.service enabled & started! Open http://$(hostname -I | awk '{print $1}'):8080"
elif [ "$INSTALL_USER_AUTOSTART" = true ]; then
  bash "$REPO_DIR/robot/scripts/install_user_service.sh" "$REPO_DIR"
else
  echo "=== Done! Start console anytime via: bash $REPO_DIR/robot/run_robot_ui.sh ==="
fi
