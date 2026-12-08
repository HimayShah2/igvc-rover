#!/bin/bash
# One-time setup of the IGVC rover workspace on the Raspberry Pi 5 (Ubuntu 24.04, ROS 2 Jazzy already installed:
# docs/real_rover/DEPLOY.md section 1). Run from the cloned repo:  bash tools/real/install_rover.sh
# It installs the packages of DEPLOY.md section 2, the camera driver, the udev rules, the serial group, builds the
# workspace and adds the rover environment to ~/.bashrc. Safe to run again.
set -e
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
echo "== workspace: $WS"

sudo apt update
sudo apt install -y \
  ros-jazzy-ros-base python3-colcon-common-extensions python3-rosdep \
  ros-jazzy-robot-state-publisher ros-jazzy-joint-state-publisher ros-jazzy-xacro \
  ros-jazzy-tf2-ros ros-jazzy-sensor-msgs-py ros-jazzy-cv-bridge \
  ros-jazzy-joy ros-jazzy-teleop-twist-joy \
  ros-jazzy-image-transport ros-jazzy-image-transport-plugins \
  ros-jazzy-rosidl-default-generators ros-jazzy-rosidl-default-runtime \
  ros-jazzy-v4l2-camera \
  python3-numpy python3-opencv python3-yaml python3-serial python3-pyzbar libzbar0 v4l-utils

echo "== udev rules (Mega, LiDAR; camera aliases: see docs/real_rover/DEPLOY.md section 3b)"
bash "$WS/tools/setup_udev_rules.sh"
sudo usermod -aG dialout,video "$USER"

echo "== build"
source /opt/ros/jazzy/setup.bash
(cd "$WS" && colcon build --symlink-install)

LINE="source $WS/tools/real/rover_env.sh"
grep -qxF "$LINE" ~/.bashrc || echo "$LINE" >> ~/.bashrc
mkdir -p "$HOME/routes"
echo "== done. Log out and in once (dialout/video groups), then: rover_help"
echo "   Set ROS_DOMAIN_ID / IGVC_ROUTE / cameras at the top of tools/real/rover_env.sh."
