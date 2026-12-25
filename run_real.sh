#!/usr/bin/env bash
set -e

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# 1) Source ROS 2 Jazzy + micro-ROS agent + workspace
source /opt/ros/jazzy/setup.bash
if [ -f "$HOME/microros_ws/install/local_setup.bash" ]; then
  source "$HOME/microros_ws/install/local_setup.bash"
elif [ -f "$HOME/install/setup.bash" ]; then
  source "$HOME/install/setup.bash"
fi

if [ ! -f "$WS_DIR/install/setup.bash" ]; then
  echo "[BUILD] Building workspace at $WS_DIR..."
  (cd "$WS_DIR" && colcon build --symlink-install)
fi
source "$WS_DIR/install/setup.bash"

# Configurable parameters (Wired ESP32-CAM via Start_Wired_Camera.bat -> localhost TCP 8895!)
CAM_URL="${CAM_URL:-tcp://127.0.0.1:8895}"
TARGET_SPEED="${TARGET_SPEED:-0.25}"
TRACK_LENGTH="${TRACK_LENGTH:-0.0}"
TICKS_PER_REV="${TICKS_PER_REV:-1496.0}"
BLACK_THRESH="${BLACK_THRESH:-145}"
CONTRAST_THRESH="${CONTRAST_THRESH:-22}"
ROI_TOP_RATIO="${ROI_TOP_RATIO:-0.55}"
CAM_HEIGHT="${CAM_HEIGHT:-0.230}"
CAM_PITCH="${CAM_PITCH:-0.55}"

WSL_IP="$(ip -4 addr show eth0 2>/dev/null | awk '/inet / {print $2}' | cut -d/ -f1 | head -n 1)"

echo "============================================================"
echo "  MCT443s Team 17 AMR - Real Hardware Control Launcher"
echo "============================================================"
echo "  Main ESP32 (Wi-Fi) : micro-ROS Agent ${WSL_IP:-unknown}:8888"
echo "  ESP32-CAM (Wired)  : ${CAM_URL} (run Start_Wired_Camera.bat on Desktop)"
echo "  Default Speed      : ${TARGET_SPEED} m/s | Track Limit: ${TRACK_LENGTH} m"
echo "============================================================"

# 2) Ensure micro_ros_agent is running on UDP 8888
STARTED_AGENT=0
AGENT_PID=""
cleanup() {
  if [ "$STARTED_AGENT" -eq 1 ] && [ -n "$AGENT_PID" ]; then
    echo ""
    echo "[STOP] Stopping micro_ros_agent (PID $AGENT_PID)..."
    kill "$AGENT_PID" 2>/dev/null || true
  fi
}
trap cleanup EXIT INT TERM

if pgrep -x micro_ros_agent >/dev/null 2>&1; then
  echo "[OK] micro_ros_agent is already running on UDP 8888."
else
  echo "[NET] Starting micro_ros_agent udp4 --port 8888 -v4 in background..."
  ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888 -v4 > /tmp/micro_ros_agent.log 2>&1 &
  AGENT_PID=$!
  STARTED_AGENT=1
  sleep 1.5
fi

CHOICE="${1:-}"
if [ -z "$CHOICE" ]; then
  echo ""
  echo "Choose task:"
  echo "  [1] Task 1: Single-Lane Following (Camera + IMU + Encoders)"
  echo "  [2] Task 2: Obstacle Avoidance & Lane Switching (+ ToF)"
  echo "============================================================"
  read -rp "Enter choice [1 or 2]: " CHOICE
fi

launch_task() {
  local TASK_NUM="$1"
  echo ""
  echo "[LAUNCH] Opening Task ${TASK_NUM} Control Window (starts IDLE/STOPPED)."
  echo "         Click [START TASK ${TASK_NUM}] to run, or [STOP] / Spacebar anytime!"
  echo "         REMINDER: Make sure Start_Wired_Camera.bat on Desktop is running!"
  echo ""
  ros2 launch amr_bringup bringup_real.launch.py \
    task:="${TASK_NUM}" \
    enable_motion:=false \
    stop_on_lane_lost:=true \
    gui:=true \
    rviz:=false \
    target_speed:="${TARGET_SPEED}" \
    track_length:="${TRACK_LENGTH}" \
    cam_url:="${CAM_URL}" \
    ticks_per_rev:="${TICKS_PER_REV}" \
    black_threshold:="${BLACK_THRESH}" \
    contrast_thresh:="${CONTRAST_THRESH}" \
    roi_top_ratio:="${ROI_TOP_RATIO}" \
    camera_height:="${CAM_HEIGHT}" \
    camera_pitch:="${CAM_PITCH}"
}

case "$CHOICE" in
  1|task1)
    launch_task 1
    ;;
  2|task2)
    launch_task 2
    ;;
  *)
    echo "Invalid choice '$CHOICE'. Enter 1 or 2."
    exit 1
    ;;
esac
