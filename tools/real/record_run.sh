#!/usr/bin/env bash
# Record one field run to ~/runs/<label>_<date-time> (ros2 bag, MCAP). Start it in a second terminal AFTER the launch, stop with Ctrl-C.
#   bash ~/igvc-rover/tools/real/record_run.sh drift10m
#   CAMERA=1 bash ~/igvc-rover/tools/real/record_run.sh camstop      (adds the compressed camera images: about 1 MB/s)
# Afterwards: python3 ~/igvc-rover/tools/real/bag_to_csv.py ~/runs/<folder>    -> one CSV per topic family, for plots and the results table.
set -u
LABEL="${1:-run}"
OUT="$HOME/runs/${LABEL}_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$HOME/runs"
TOPICS=(/pose /odometry/filtered_own /cmd_vel /imu/data /scan /obstacle_list /target_waypoint /target_heading /estop
        /battery_voltage /vo_speed /slip_ratio /speed_limit /planner_pause /encoder_state /lane_offset_v2 /rosout
        /qr_detection /checkpoint_correction /zone_edge /zone_edge_arm)   # STOP sign / light events, pose fixes (ramp foot, zone edge)
[ "${CAMERA:-0}" = "1" ] && TOPICS+=(/camera/image_annotated/compressed /camera_down/image_raw/compressed)
echo "recording ${#TOPICS[@]} topics to $OUT  (Ctrl-C stops)"
df -h "$HOME" | tail -1 | awk '{print "free disk: " $4}'
exec ros2 bag record -s mcap -o "$OUT" "${TOPICS[@]}"
