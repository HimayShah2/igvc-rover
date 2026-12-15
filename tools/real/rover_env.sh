# IGVC rover environment. Source it in every shell on the Pi and on the team laptop:
#   source ~/igvc-rover/tools/real/rover_env.sh
# install_rover.sh adds that line to ~/.bashrc. Change the values below for your venue, nothing else.

# ---- values to set once (ASSUMED defaults from docs/real_rover/DEPLOY.md) ----
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-10}"          # same on the Pi and the laptop; never 43 (simulator) or 77 (GUI selftest)
export IGVC_ROUTE="${IGVC_ROUTE:-$HOME/routes/venue.yaml}"   # route file of the venue (docs/real_rover/ROUTE_AND_MAP.md)
export IGVC_TOP_CAMERA_USB="${IGVC_TOP_CAMERA_USB:-true}"   # true = USB top webcam (signs, lights, QR) on /dev/video_top
export IGVC_DOWN_CAMERA="${IGVC_DOWN_CAMERA:-false}"        # true = bottom webcam on /dev/video_down. FALSE for the 2026 map (no guide line, no lane)
export IGVC_LANE="${IGVC_LANE:-false}"                      # lane_enabled: true = lane / tape logic (needs a painted line). FALSE for the 2026 map
export IGVC_ZONE_DETECT="${IGVC_ZONE_DETECT:-false}"        # zone_detect: true = bottom camera finds the NAV STOP / PARK box edge (NEEDS OWNER OK, default off)
export IGVC_AXIS_FIXES="${IGVC_AXIS_FIXES:-true}"           # axis_fixes: true = pose_fix_node (single-axis fixes at zone edges / ramp foot, ids 210-214) + zone_edge_node always armed. Starts the BOTTOM camera driver: needs it FITTED and a venue map in IGVC_MAP_FILE. Set false without the bottom camera
export IGVC_START_X="${IGVC_START_X:-0.0}"                 # measured start offset from the route origin (m, route frame); 0 = on the START box centre
export IGVC_START_Y="${IGVC_START_Y:-0.0}"
export IGVC_START_YAW="${IGVC_START_YAW:-0.0}"             # rad, 0 = facing +x
export IGVC_MAP_FILE="${IGVC_MAP_FILE:-}"                   # venue map (hard boundary + soft walls), e.g. $IGVC_WS/tools/real/routes/competition_2026_map.yaml; empty = off (passed as map_file:=none)
# Wi-Fi blocks multicast? Set the other computer's IP here (on the Pi: the laptop IP; on the laptop: the Pi IP):
# export ROS_STATIC_PEERS="192.168.1.20"

# ---- do not change below ----
IGVC_WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
export IGVC_WS
source /opt/ros/jazzy/setup.bash
if [ -f "$IGVC_WS/install/setup.bash" ]; then
  source "$IGVC_WS/install/setup.bash"
else
  echo "rover_env: workspace not built yet: run  rover_build" >&2
fi

rover_build() { (cd "$IGVC_WS" && colcon build --symlink-install) && source "$IGVC_WS/install/setup.bash"; }
# Full stack (the rover DRIVES once /pose exists: wheels off the ground for first runs, hand on the E-stop).
rover_start() {
  if [ ! -f "$IGVC_ROUTE" ]; then echo "rover_start: route file $IGVC_ROUTE not found (rover would stay IDLE)" >&2; return 1; fi
  ros2 launch igvc_bringup rover_bringup.launch.py route_file:="$IGVC_ROUTE" \
    top_camera_usb:="$IGVC_TOP_CAMERA_USB" down_camera:="$IGVC_DOWN_CAMERA" lane_enabled:="$IGVC_LANE" zone_detect:="$IGVC_ZONE_DETECT" axis_fixes:="$IGVC_AXIS_FIXES" map_file:="${IGVC_MAP_FILE:-none}" start_x:="$IGVC_START_X" start_y:="$IGVC_START_Y" start_yaw:="$IGVC_START_YAW" "$@"
}
# Same stack without a route: everything runs, the rover does NOT move (safe launch test).
rover_dry() { ros2 launch igvc_bringup rover_bringup.launch.py top_camera_usb:="$IGVC_TOP_CAMERA_USB" down_camera:="$IGVC_DOWN_CAMERA" lane_enabled:="$IGVC_LANE" zone_detect:="$IGVC_ZONE_DETECT" axis_fixes:="$IGVC_AXIS_FIXES" map_file:="${IGVC_MAP_FILE:-none}" start_x:="$IGVC_START_X" start_y:="$IGVC_START_Y" start_yaw:="$IGVC_START_YAW" "$@"; }
rover_estop()  { ros2 topic pub --once /estop std_msgs/msg/Bool "{data: true}"; }
rover_clear()  { ros2 topic pub --once /estop std_msgs/msg/Bool "{data: false}"; }   # release the hardware switch first
rover_check()  { python3 "$IGVC_WS/tools/real/check_topic_rates.py" "$@"; }
rover_gui()    { python3 "$IGVC_WS/tools/tuning/igvc_tuner_gui.py" "$@"; }   # on the laptop
rover_help() {
  echo "rover_build  build the workspace          rover_dry    start without route (no motion)"
  echo "rover_start  start with \$IGVC_ROUTE       rover_estop / rover_clear   software E-stop"
  echo "rover_check  topic rates                  rover_gui    tuning GUI (laptop)"
  echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID  route=$IGVC_ROUTE  top_usb=$IGVC_TOP_CAMERA_USB  down=$IGVC_DOWN_CAMERA"
}
