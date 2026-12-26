#!/usr/bin/env bash
set -eo pipefail

# One-click RDK X5 setup & read-only preflight check.
# Usage:
#   bash robot/deploy_rdk.sh --check-only       # Read-only hardware & dependency audit
#   bash robot/deploy_rdk.sh                    # Install deps + build C++/Python packages
#   bash robot/deploy_rdk.sh --install-service         # Enable root systemd service on boot (needs sudo)
#   bash robot/deploy_rdk.sh --install-user-autostart  # Enable user-level autostart on boot (NO sudo needed)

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
  echo "  [INFO] USB Bus 001 device count: $BUS1_COUNT (Astra configured for 320x240@15Hz MJPEG to fit USB 2.0)"
fi
ACTIVE_ROS=$(pgrep -af "turn_on_wheeltec|lslidar|astra_camera|usb_cam_node_exe|slam_toolbox|motion_gated_slam|nav2|robot_stack.launch.py|component_container|bridge\.py" | grep -v "deploy_rdk\.sh" || true)
if [ -n "$ACTIVE_ROS" ]; then
  echo "  [WARN] Active ROS/driver processes currently occupying hardware:"
  echo "$ACTIVE_ROS" | sed 's/^/         /'
  echo "         (Stop old nodes or run 'sudo systemctl stop wheeltec-web' before manual launch)"
else
  echo "  [OK]   No conflicting ROS/driver processes occupying serial or USB ports"
fi
echo "  [INFO] Rootfs free space: $(df -h / | awk 'NR==2{print $4}')"

if [ "$CHECK_ONLY" = true ]; then
  echo "=== Check-only mode complete (no changes made) ==="
  exit 0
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
  echo "  [OFFLINE HOTSPOT MODE] No external internet — skipping apt-get (using built-in Nav2 ObstacleLayer & twist_mux fallback)"
  if [ -d "$REPO_DIR/robot/offline_py" ]; then
    mkdir -p "$HOME/.local/lib/python3.10/site-packages"
    cp -rn "$REPO_DIR/robot/offline_py/"* "$HOME/.local/lib/python3.10/site-packages/" 2>/dev/null || true
  fi
  python3 -c "import fastapi, uvicorn, websockets, starlette; print('  [OK] Python web stack ready offline')"
fi

# Validate before installation. Offline user autostart must also work without sudo.
if [ "$INSTALL_SERVICE" = true ] || sudo -n true 2>/dev/null; then
  DATE_RULE='wheeltec ALL=(ALL) NOPASSWD: /bin/date, /usr/bin/date'
  sudo visudo -cf - <<< "$DATE_RULE"
  sudo install -o root -g root -m 0440 /dev/stdin /etc/sudoers.d/wheeltec-date <<< "$DATE_RULE"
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
  echo "=== 4. Stopping any leftover manual driver processes & enabling wheeltec-web.service ==="
  sudo systemctl stop wheeltec-web.service 2>/dev/null || true
  pkill -f "turn_on_wheeltec_robot|wheeltec_lidar|wheeltec_camera|usb_cam_node_exe|republish_color_compressed|republish_depth_compressed|lslidar_driver_node|astra_camera_node" 2>/dev/null || true
  sleep 1
  sed "s|/home/wheeltec/WHEELTEC|$REPO_DIR|g" "$REPO_DIR/robot/systemd/wheeltec-web.service" \
    | sudo tee /etc/systemd/system/wheeltec-web.service >/dev/null
  sudo systemctl daemon-reload
  sudo systemctl enable --now wheeltec-web.service
  echo "  [OK] wheeltec-web.service enabled & started! Open http://$(hostname -I | awk '{print $1}'):8080"
elif [ "$INSTALL_USER_AUTOSTART" = true ]; then
  echo "=== 4. Installing zero-sudo user autostart (XFCE desktop + systemd --user) ==="
  mkdir -p "$HOME/.config/autostart" "$HOME/.config/systemd/user" "$HOME/maps"
  cat > "$HOME/.config/systemd/user/wheeltec-web.service" <<EOF
[Unit]
Description=WHEELTEC v2 Autonomous Mapping, Navigation & Web Console
After=default.target

[Service]
Type=simple
WorkingDirectory=$REPO_DIR
Environment=MAP_DIR=$HOME/maps
Environment=PORT=8080
ExecStart=/bin/bash $REPO_DIR/robot/run_robot_ui.sh
StandardOutput=append:$HOME/maps/web_ui.log
StandardError=append:$HOME/maps/web_ui.log
Restart=always
RestartSec=3
KillMode=control-group
TimeoutStopSec=15

[Install]
WantedBy=default.target
EOF
  cat > "$HOME/.config/autostart/wheeltec-web.desktop" <<'EOF'
[Desktop Entry]
Type=Application
Name=WHEELTEC v2 Web Console
Exec=/usr/bin/systemctl --user start wheeltec-web.service
Hidden=false
NoDisplay=false
X-GNOME-Autostart-enabled=true
EOF
  if old_cron=$(crontab -l 2>/dev/null) && grep -qE '^[[:space:]]*@reboot[[:space:]].*run_robot_ui\.sh' <<< "$old_cron"; then
    sed '/^[[:space:]]*@reboot[[:space:]].*run_robot_ui\.sh/d' <<< "$old_cron" | crontab - 2>/dev/null || true
  fi
  export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}"
  systemctl --user daemon-reload
  systemctl --user enable --now wheeltec-web.service
  echo "  [OK] User autostart enabled & web console started! Open http://$(hostname -I | awk '{print $1}'):8080"
else
  echo "=== Done! Start console anytime via: bash $REPO_DIR/robot/run_robot_ui.sh ==="
fi
