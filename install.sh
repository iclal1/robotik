#!/usr/bin/env bash
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

echo "[INFO] Configuring system locale to en_US.UTF-8..."
locale
sudo apt update && sudo apt install -y locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

echo "[INFO] Enabling Ubuntu Universe repository..."
sudo apt install -y software-properties-common
sudo add-apt-repository -y universe

echo "[INFO] Adding ROS 2 APT repository..."
sudo apt update && sudo apt install -y curl
export ROS_APT_SOURCE_VERSION=$(curl -fsSL -o /dev/null -w '%{url_effective}' https://github.com/ros-infrastructure/ros-apt-source/releases/latest | awk -F/ '{print $NF}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
rm -f /tmp/ros2-apt-source.deb

echo "[INFO] Updating system packages..."
sudo apt update && sudo apt upgrade -y

echo "[INFO] Installing ROS 2 Humble, Dev Tools, and Ignition Fortress..."
sudo apt install -y ros-humble-desktop ros-dev-tools ignition-fortress ros-humble-ros-gz ripgrep

echo "[INFO] Sourcing ROS 2 Humble environment..."
source /opt/ros/humble/setup.bash

echo "[INFO] Navigating to script directory: ${SCRIPT_DIR}"
cd "${SCRIPT_DIR}"

echo "[INFO] Initializing and updating rosdep..."
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
    sudo rosdep init
fi
rosdep update

echo "[INFO] Installing workspace dependencies..."
rosdep install --from-paths src --ignore-src -r -y

echo "[INFO] Building workspace with colcon..."
colcon build --symlink-install

echo "[INFO] Sourcing local workspace..."
source install/setup.bash

echo "[INFO] Verifying installed ROS 2 packages..."
ros2 pkg list | rg 'competition_|nav2_|slam_toolbox|ros_gz'

echo "[SUCCESS] Installation and build completed successfully."