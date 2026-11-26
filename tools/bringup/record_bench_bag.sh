#!/usr/bin/env bash
set -euo pipefail

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
  cat <<'EOF'
Usage: tools/bringup/record_bench_bag.sh [OUTPUT_DIR]

Records core IGVC bench/field topics to a ROS 2 bag:
  /scan /camera/image_raw /imu/data /encoder_state /cmd_vel /pose

Requires ROS 2 Jazzy + workspace sourced.
EOF
  exit 0
fi

OUT_DIR="${1:-rosbag2_bench_$(date +%Y%m%d_%H%M%S)}"
echo "Recording IGVC bench bag to: ${OUT_DIR}"
exec ros2 bag record -o "${OUT_DIR}" \
  /scan \
  /camera/image_raw \
  /imu/data \
  /encoder_state \
  /cmd_vel \
  /pose
