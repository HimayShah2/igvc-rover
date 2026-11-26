# IGVC Rover Hardware Bring-Up Kit (`tools/bringup/`)

> **Important**: None of the live hardware checks here can run without physical rover hardware (Raspberry Pi 5, ESP32 boards, RPLiDAR, BNO085, and Camera Module 3). Only syntax checks, `--help`, and dry launch argument inspection were run in this workspace.

## Contents

| File | Purpose |
| :--- | :--- |
| [99-igvc-rover.rules](file:///home/himayspc/igvc-rover-master/tools/bringup/99-igvc-rover.rules) | udev rules creating persistent aliases for the 6 ESP32s (`/dev/esp32_motor_a`, `/dev/esp32_motor_b`, `/dev/esp32_arm`, `/dev/esp32_imu`, `/dev/esp32_safety`, `/dev/esp32_aux`, plus `ttyESP32_*` symlinks) and `/dev/ttyRPLIDAR`. Replace `REPLACE_WITH_*_SERIAL` placeholders with actual `udevadm` serials. |
| [bench.launch.py](file:///home/himayspc/igvc-rover-master/tools/bringup/bench.launch.py) | Standalone ROS 2 launch file starting only real hardware drivers (`serial_bridge_node`, `sllidar_ros2`, optional `camera_ros`, and single-source IMU selection) with **no Gazebo**. |
| [record_bench_bag.sh](file:///home/himayspc/igvc-rover-master/tools/bringup/record_bench_bag.sh) | Records `/scan`, `/camera/image_raw`, `/imu/data`, `/encoder_state`, `/cmd_vel`, and `/pose` to a ROS 2 bag. |
| [CALIBRATION.md](file:///home/himayspc/igvc-rover-master/tools/bringup/CALIBRATION.md) | Step-by-step procedures for wheel radius (10 m roll), effective track width (10-turn spin), camera intrinsics/extrinsics, LiDAR yaw offset, and BNO085 Game Rotation Vector tare. |
| [calibrate_kinematics.py](file:///home/himayspc/igvc-rover-master/tools/bringup/calibrate_kinematics.py) | CLI helper computing `wheel_radius` and `track_width` from encoder ticks and measured distance/turns. |
| [test_bench_serial.py](file:///home/himayspc/igvc-rover-master/tools/bringup/test_bench_serial.py) | Wheels-off-ground motor test against real serial (`/dev/esp32_motor_a`) checking 50 Hz rate, F/R/L/R signs, and 500 ms `/cmd_vel` watchdog stop. |

## Day-1 Dry Verification (No Hardware)
```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch tools/bringup/bench.launch.py --show-args
python3 tools/bringup/calibrate_kinematics.py --help
python3 tools/bringup/test_bench_serial.py --help
bash tools/bringup/record_bench_bag.sh --help
```
