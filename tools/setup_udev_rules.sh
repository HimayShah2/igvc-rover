#!/bin/bash
set -e
echo "Setting up udev rules for IGVC Rover sensors and microcontrollers..."
sudo cp /home/himayspc/igvc-rover-master/tools/99-igvc-rover.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
echo "udev rules reloaded successfully."
