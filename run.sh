#!/usr/bin/env bash
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

echo "[INFO] Sourcing ROS 2 Humble environment..."
source /opt/ros/humble/setup.bash

echo "[INFO] Navigating to script directory: ${SCRIPT_DIR}"
cd "${SCRIPT_DIR}"

echo "[INFO] Installing workspace dependencies..."
rosdep install --from-paths src --ignore-src -r -y

echo "[INFO] Building workspace with colcon..."
colcon build --symlink-install

echo "[INFO] Sourcing local workspace..."
source install/setup.bash

echo "[INFO] Launching competition mapping..."
ros2 launch competition_bringup competition_mapping.launch.py gui:=false rviz:=true