# IGVC Rover Hardware Bring-Up Kit (`tools/bringup/`)

> **Important**: None of the live hardware checks here can run without physical rover hardware (Raspberry Pi 5, Arduino Mega 2560, RPLiDAR, BNO085, and Camera). Only syntax checks, `--help`, and dry launch argument inspection were run in this workspace.

## Contents

| File | Purpose |
| :--- | :--- |
| [99-igvc-rover.rules](99-igvc-rover.rules) | OLDER udev rules with a `REPLACE_WITH_RPLIDAR_SERIAL` placeholder. Do NOT install this file. The rules that `tools/setup_udev_rules.sh` and `docs/bringup/SETUP_RASPBERRY_PI.md` install are `tools/99-igvc-rover.rules` (aliases `/dev/ttyMEGA`, `/dev/rplidar`, `/dev/ttyRPLIDAR`, no serial placeholder). The ESP32 aliases are archived in `archive/esp32/udev/`. |
| [bench.launch.py](bench.launch.py) | Standalone ROS 2 launch file starting only real hardware drivers (`serial_bridge_node`, `sllidar_ros2`, optional `camera_ros`, and single-source IMU selection) with **no Gazebo**. |
| [record_bench_bag.sh](record_bench_bag.sh) | Records `/scan`, `/camera/image_raw`, `/imu/data`, `/encoder_state` (seq and E-stop only: no wheel encoders), `/cmd_vel`, and `/pose` to a ROS 2 bag. |
| [CALIBRATION.md](CALIBRATION.md) | Procedures for wheel radius (by hand), motor model and track width (IMU floor tests; no encoders), camera intrinsics/extrinsics, LiDAR yaw offset, and the BNO085 tare. |
| [calibrate_kinematics.py](calibrate_kinematics.py) | Encoder-tick helper for `wheel_radius` and `track_width`. NOT usable on the real rover: it has no wheel encoders (ticks are 0). Kept for a simulator or a future encoder fit. |

## Day-1 Dry Verification (No Hardware)
```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch tools/bringup/bench.launch.py --show-args
python3 tools/bringup/calibrate_kinematics.py --help
bash tools/bringup/record_bench_bag.sh --help
```
