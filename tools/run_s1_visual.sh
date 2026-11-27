#!/usr/bin/env bash
# Watch S1 (path following + static obstacle avoidance) in the Gazebo 3D GUI.
#   Terminal 1:  ./tools/run_gazebo_gui.sh stage1 --no-stack      (or stage2 for the cones/barrels; --no-stack = world + sensors only)
#   Terminal 2:  ./tools/run_s1_visual.sh lane | obstacles | turn | <goal_x> <goal_y>
# Starts the same nodes the S1 tests use (pose estimator, LiDAR obstacles, camera lane cue, local planner), then sends the goal.
# Ctrl-C stops exactly the processes this script started (literal PIDs, no pattern kills).
set -o pipefail
case "${1:-lane}" in
  lane)      GX=5.8;  GY=0.0 ;;    # start (0,0): follow the carpet lane
  obstacles) GX=13.5; GY=0.0 ;;    # start (5.5,0): cones, barrels, crate
  turn)      GX=12.5; GY=3.2 ;;    # start (6,0): left-turn leg
  *)         GX="$1"; GY="${2:-0.0}" ;;
esac
source /opt/ros/jazzy/setup.bash
source "$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/install/setup.bash"
if ros2 node list 2>/dev/null | grep -qE "local_planner_node|pose_estimator_node"; then
  echo "ERROR: planner/estimator nodes are already running on this ROS domain (a previous run_s1_visual.sh or the full stack)."
  echo "Stop them first (Ctrl-C in the terminal that started them), otherwise two planners fight and the rover drives the wrong way."
  exit 1
fi
PIDS=()
cleanup() { echo; echo "stopping ${#PIDS[@]} nodes"; for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null; done; sleep 2; for p in "${PIDS[@]}"; do kill -TERM "$p" 2>/dev/null; done; exit 0; }
trap cleanup INT TERM
run() { ros2 run "$1" "$2" --ros-args -p use_sim_time:=true "${@:3}" >/dev/null 2>&1 & PIDS+=($!); }
run igvc_localization pose_estimator_node -p test_mode:=true
run igvc_localization checkpoint_correction_node
run igvc_perception lidar_obstacle_node
run igvc_perception dynamic_obstacle_node
run igvc_perception camera_node
run igvc_perception lane_estimator_node
run igvc_planning local_planner_node
sleep 6
echo "goal = ($GX, $GY). Watch the rover in Gazebo. Ctrl-C to stop."
ros2 topic pub -r 5 /target_waypoint geometry_msgs/msg/PoseStamped "{header: {frame_id: odom}, pose: {position: {x: $GX, y: $GY}}}" >/dev/null &
PIDS+=($!)
wait
