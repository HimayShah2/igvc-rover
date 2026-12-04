# IGVC Rover Hardware Bring-Up Kit (`tools/bringup/`)

> **Important**: None of the live hardware checks here can run without physical rover hardware (Raspberry Pi 5, Arduino Mega 2560, RPLiDAR, BNO085, and Camera Module 3). Only syntax checks, `--help`, and dry launch argument inspection were run in this workspace.

## Contents

| File | Purpose |
| :--- | :--- |
| [99-igvc-rover.rules](file:///home/himayspc/igvc-rover-master/tools/bringup/99-igvc-rover.rules) | udev rules creating the persistent aliases `/dev/ttyMEGA` (Arduino Mega) and `/dev/ttyRPLIDAR`. Replace the `REPLACE_WITH_RPLIDAR_SERIAL` placeholder with the actual `udevadm` serial. (The ESP32 aliases are archived in `archive/esp32/udev/`.) |
| [bench.launch.py](file:///home/himayspc/igvc-rover-master/tools/bringup/bench.launch.py) | Standalone ROS 2 launch file starting only real hardware drivers (`serial_bridge_node`, `sllidar_ros2`, optional `camera_ros`, and single-source IMU selection) with **no Gazebo**. |
| [record_bench_bag.sh](file:///home/himayspc/igvc-rover-master/tools/bringup/record_bench_bag.sh) | Records `/scan`, `/camera/image_raw`, `/imu/data`, `/encoder_state`, `/cmd_vel`, and `/pose` to a ROS 2 bag. |
| [CALIBRATION.md](file:///home/himayspc/igvc-rover-master/tools/bringup/CALIBRATION.md) | Step-by-step procedures for wheel radius (10 m roll), effective track width (10-turn spin), camera intrinsics/extrinsics, LiDAR yaw offset, and BNO085 Game Rotation Vector tare. |
| [calibrate_kinematics.py](file:///home/himayspc/igvc-rover-master/tools/bringup/calibrate_kinematics.py) | CLI helper computing `wheel_radius` and `track_width` from encoder ticks and measured distance/turns. |

## Day-1 Dry Verification (No Hardware)
```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch tools/bringup/bench.launch.py --show-args
python3 tools/bringup/calibrate_kinematics.py --help
bash tools/bringup/record_bench_bag.sh --help
```
