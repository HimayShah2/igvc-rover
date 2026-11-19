#!/bin/bash
# Installs ROS 2 Jazzy Jalisco on Ubuntu 24.04 LTS (Noble)
set -e

echo "=== Installing ROS 2 Jazzy Jalisco on Ubuntu 24.04 ==="
sudo apt update && sudo apt install -y locales curl gnupg2 lsb-release
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# Add ROS 2 apt repository
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

sudo apt update
sudo apt install -y ros-jazzy-ros-base python3-colcon-common-extensions python3-rosdep

# Initialize rosdep if not present
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
    sudo rosdep init
fi
rosdep update

echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
echo "=== ROS 2 Jazzy Installation Complete ==="
