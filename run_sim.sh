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
if [ -z "$CHOICE" ]; then
  echo "=========================================="
  echo "  MCT443s Team 17 AMR - Simulation Runner"
  echo "=========================================="
  echo "  [1] Run Task 1 (Single-Lane Following)"
  echo "  [2] Run Task 2 (Two-Lane Obstacle Avoidance)"
  echo "=========================================="
  read -rp "Enter choice [1 or 2]: " CHOICE
fi

# Clean up any leftover Gazebo processes from a previous run so worlds don't collide
pkill -f "gz-sim-main" 2>/dev/null || true
pkill -f "gz-sim-gui-client" 2>/dev/null || true
sleep 0.5

case "$CHOICE" in
  1)
    echo "Launching Task 1 Simulation... (press Ctrl+C to stop)"
    exec ros2 launch amr_bringup task1.launch.py
    ;;
  2)
    echo "Launching Task 2 Simulation... (press Ctrl+C to stop)"
    exec ros2 launch amr_bringup task2.launch.py
    ;;
  *)
    echo "Invalid choice: '$CHOICE'. Please enter 1 or 2."
    exit 1
    ;;
esac
