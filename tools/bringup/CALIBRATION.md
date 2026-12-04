# IGVC Rover Hardware Calibration Procedures

> Run these procedures on the physical Raspberry Pi 5 + chassis before competition runs.

## 1. Wheel Radius (`r`) — 10 m Straight Roll
1. Mark start and `10.00 m` finish lines on flat concrete with tape.
2. Start `bench.launch.py`, zero or record initial cumulative `/encoder_state` ticks, and push/drive the rover straight `10.00 m` without wheel slip.
3. Run:
   ```bash
   python3 tools/bringup/calibrate_kinematics.py wheel-radius --ticks <AVG_TICKS> --distance 10.0
   ```
4. Update `wheel_radius` in `src/igvc_bringup/config/rover_params.yaml` and `wheel_radius` in `src/igvc_description/config/robot_geometry.yaml` (the Mega firmware takes `WHEEL_RADIUS` from it).

## 2. Effective Track Width (`W`) — 10-Turn In-Place Spin
1. Place rover on competition surface; mark initial heading on floor.
2. Command low-speed in-place rotation for **10 full turns** (`3600 deg` = `20 * pi` rad) while recording `/encoder_state` and `/imu/data`.
3. Run:
   ```bash
   python3 tools/bringup/calibrate_kinematics.py track-width \
     --left-ticks <L_TICKS> --right-ticks <R_TICKS> --turns 10 --wheel-radius <R>
   ```
4. Update `track_width` in `rover_params.yaml` and `track_width` in `src/igvc_description/config/robot_geometry.yaml` (the Mega firmware takes `TRACK_WIDTH` from it).

## 3. Camera Intrinsics & Extrinsics (RPi Camera Module 3 Wide)
1. Print a 9x6 checkerboard (`25 mm` squares) and run `ros2 run camera_calibration cameracalibrator --size 8x5 --square 0.025 --ros-args -r image:=/camera/image_raw`.
2. Measure physical mount `(x, y, z, pitch)` relative to `base_link` and verify against `rover.urdf.xacro` (`x=0.325, z=0.40`).

## 4. LiDAR Yaw Offset (`lidar_link` Alignment)
1. Point rover straight at a flat wall `2.0 m` ahead (`x = +2.0 m` in `base_link`).
2. Inspect `/scan` angle at minimum range; if non-zero (`delta_yaw`), update the `lidar_joint` yaw in `rover.urdf.xacro` or `laser_yaw_offset` parameter.

## 5. BNO085 Tare (Game Rotation Vector)
1. Keep rover stationary for 3 s after power-up on flat ground so gyro bias settles.
2. Verify `/imu/data` reports `~0.0` roll/pitch and stable yaw (`<= 0.5 deg/min` drift in Game Rotation Vector mode).
3. Record initial yaw offset `yaw_0` at start gate if starting heading is referenced to arena `+X`.
