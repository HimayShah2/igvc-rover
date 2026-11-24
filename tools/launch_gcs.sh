#!/bin/bash
# =============================================================================
# IGVC Autonomous Rover — Ground Control Station (GCS) Launcher
# Robofest Gujarat 6.0 | ROS 2 Jazzy Jalisco
# =============================================================================

set -e

WORKSPACE_DIR="/home/himayspc/igvc-rover-master"
cd "$WORKSPACE_DIR"

# Source ROS 2 environment
if [ -f "/opt/ros/jazzy/setup.bash" ]; then
    source /opt/ros/jazzy/setup.bash
else
    echo "❌ Error: ROS 2 Jazzy not found in /opt/ros/jazzy/"
    exit 1
fi

if [ -f "$WORKSPACE_DIR/install/setup.bash" ]; then
    source "$WORKSPACE_DIR/install/setup.bash"
else
    echo "⚠️ Warning: Workspace not built. Building igvc_bringup..."
    colcon build --symlink-install --packages-select igvc_bringup
    source "$WORKSPACE_DIR/install/setup.bash"
fi

# Detect local IP address for remote access
ROVER_IP=$(hostname -I 2>/dev/null | awk '{print $1}' || echo "localhost")

echo "==========================================================================="
echo "🚀 STARTING IGVC ROVER GROUND CONTROL STATION (GCS)"
echo "==========================================================================="
echo "  📡 Local Access:       http://localhost:8080"
echo "  📶 Remote Wi-Fi Access: http://${ROVER_IP}:8080"
echo "  🛑 Emergency Stop:     Available in Top Bar & Spacebar"
echo "==========================================================================="

# Optionally open local browser if DISPLAY is present
if [ -n "$DISPLAY" ]; then
    (sleep 1.5 && (xdg-open "http://localhost:8080" 2>/dev/null || true)) &
fi

exec ros2 run igvc_bringup dashboard_node
