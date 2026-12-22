#!/usr/bin/env bash
set -e

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

if [ -f /opt/ros/lyrical/setup.bash ]; then
  source /opt/ros/lyrical/setup.bash
elif [ -f /opt/ros/jazzy/setup.bash ]; then
  source /opt/ros/jazzy/setup.bash
else
  echo "ERROR: No ROS 2 setup.bash found in /opt/ros/lyrical or /opt/ros/jazzy."
  exit 1
fi

if [ ! -f "$WS_DIR/install/setup.bash" ]; then
  echo "Workspace not built yet. Building with colcon..."
  cd "$WS_DIR"
  colcon build --symlink-install
fi

source "$WS_DIR/install/setup.bash"

CHOICE="${1:-}"
CAM_IP="${2:-}"
SPEED="${3:-}"

if [ -z "$CHOICE" ]; then
  echo "===================================================="
  echo "  MCT443s Team 17 AMR - Real Hardware Runner"
  echo "===================================================="
  echo "  [1] Run Task 1 (Single-Lane Following)"
  echo "  [2] Run Task 2 (Two-Lane Obstacle Avoidance + ToF)"
  echo "  [3] Sensors & RViz Check ONLY (no wheel motion)"
  echo "===================================================="
  read -rp "Enter choice [1, 2, or 3]: " CHOICE
fi

if [ -z "$CAM_IP" ]; then
  read -rp "Enter ESP32-CAM IP (e.g. 192.168.137.50, or blank to skip): " CAM_IP
fi

if [ -z "$SPEED" ] && [ "$CHOICE" != "3" ]; then
  read -rp "Target speed [m/s] (Enter for 0.30 safe start, or 0.45..0.65 for fast): " SPEED
fi
SPEED="${SPEED:-0.30}"

CAM_URL=""
if [ -n "$CAM_IP" ]; then
  if [[ "$CAM_IP" == http://* ]]; then
    CAM_URL="$CAM_IP"
  else
    CAM_URL="http://${CAM_IP}:81/stream"
  fi
fi

case "$CHOICE" in
  1)
    echo "Launching Real Hardware Task 1 (speed=${SPEED} m/s)..."
    exec ros2 launch amr_bringup bringup_real.launch.py \
      task:=1 enable_motion:=true target_speed:="$SPEED" cam_url:="$CAM_URL"
    ;;
  2)
    echo "Launching Real Hardware Task 2 (speed=${SPEED} m/s)..."
    exec ros2 launch amr_bringup bringup_real.launch.py \
      task:=2 enable_motion:=true target_speed:="$SPEED" cam_url:="$CAM_URL"
    ;;
  3)
    echo "Launching Sensors & RViz Digital Twin Check (enable_motion:=false)..."
    exec ros2 launch amr_bringup bringup_real.launch.py \
      task:=2 enable_motion:=false cam_url:="$CAM_URL"
    ;;
  *)
    echo "Invalid choice: '$CHOICE'. Please enter 1, 2, or 3."
    exit 1
    ;;
esac
