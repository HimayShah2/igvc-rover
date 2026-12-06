#!/bin/bash
set -e
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
echo "Setting up udev rules for IGVC Rover sensors and microcontrollers..."
sudo cp "$SCRIPT_DIR/99-igvc-rover.rules" /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
echo "udev rules reloaded successfully."
