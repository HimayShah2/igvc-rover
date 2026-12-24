# IGVC Rover Hardware Calibration Procedures

> Run these procedures on the physical Raspberry Pi 5 + chassis before competition runs.
> **The real rover has NO wheel encoders** (`docs/INVENTORY_FINAL.md`, `CLAUDE.md` section 1). Earlier versions of this file used encoder ticks
> (`/encoder_state`, 39,524 counts per revolution). Those steps cannot work: the Mega sends ticks = 0. They are replaced below.
> Nothing in this file was run on the real rover.
> The full ordered list is in [docs/REAL_ROVER_TUNING_GUIDE.md](../../docs/REAL_ROVER_TUNING_GUIDE.md). It wins if the two disagree.

## 1. Wheel Radius (`r`): measure by hand
1. Measure the wheel diameter with a caliper or tape (loaded, on the floor) and divide by 2.
   Better: mark a wheel and the floor, roll the rover one full wheel turn, measure the distance, radius = distance / (2 pi).
2. Update `wheel_radius` in `src/igvc_description/config/robot_geometry.yaml` (single geometry file; `rover_params.yaml` also holds `wheel_radius`: keep both equal).
   Then run `python3 tools/geometry/gen_firmware_geometry.py` to regenerate `firmware/mega_controller/include/geometry_gen.h`, and reflash.
3. Check the top speed at full duty (about 0.74 m/s, the firmware `V_FULL_DUTY_M_S`; 60 RPM x r 0.09 m is 0.565 m/s without the firmware gain) with the motor calibration below.

## 2. Effective Track Width (`W`) and motor model: floor tests with the IMU
The IMU is the only heading source. Use it as the reference.
1. Start the real stack (`ros2 launch igvc_bringup rover_bringup.launch.py`), rover on the floor, a hand on the E-stop.
2. Run the motor calibration (it moves the rover; limits 0.3 m/s, 1.5 rad/s, 5 s):
   ```bash
   python3 tools/calibration/motor_calibration.py --confirm straight --speeds 0.1 0.2 0.3 --duration 4
   python3 tools/calibration/motor_calibration.py --confirm step --w 0.8
   python3 tools/calibration/motor_calibration.py --confirm spin --w 0.8 --duration 4
   ```
   `straight` gives `motor_gain` (you measure the distance with a tape). `step` gives `motor_tau`. `spin` gives the yaw gain
   (measured IMU yaw rate / commanded rate): a yaw gain below 1 means the effective `track_width` is larger than the geometry value.
3. Update `track_width` in `src/igvc_description/config/robot_geometry.yaml` only from a repeatable measurement, then regenerate the firmware header as in section 1.
4. Optional ground-speed check: `tools/validation/robust/flow_calib.py` (flow sensor scale). It needs the MTF-02P to publish `/vo_speed` (`enable_flow_vo`, UNVERIFIED on hardware).

`tools/bringup/calibrate_kinematics.py` is an encoder-tick helper. It is NOT usable on the real rover (no ticks). Use it only for a simulator or a future encoder fit.

## 2a. Direction and frame checks before any scale calibration
Calibrate against the floor, not against CAD: a measured number from a tape or the IMU beats a geometry value. Run these first (scripts of the `ros2-troubleshooting` skill, exit 0 PASS, 1 FAIL, 2 inconclusive; they check one property each):
```bash
python3 .agents/skills/ros2-troubleshooting/scripts/check_tf_tree.py --no-global --base base_link --sensors lidar_link,imu_link,camera_link
python3 .agents/skills/ros2-troubleshooting/scripts/check_imu_gravity.py --topic /imu/data
python3 .agents/skills/ros2-troubleshooting/scripts/check_odom_direction.py --topic /odometry/filtered_own --dist 1.0
```
`check_odom_direction.py` needs you to push the rover forward by hand about 1 m. It proves direction only, NOT distance scale or track width. Do radius before track width: a radius error contaminates the track-width test, not the other way round. (The skill's multiplier method is for `diff_drive_controller`; this rover has no such controller and no encoders, so the correction goes into `motor_gain` and the geometry file.)

## 3. Camera Intrinsics & Extrinsics
The camera is a USB webcam (FINGERS 722, field of view not published) per `docs/INVENTORY_FINAL.md`; the RPi Camera Module 3 Wide is only a recommendation and is not bought.
1. Print `docs/bringup/checkerboard_9x6_25mm.pdf` (9 x 6 inner corners, 25 mm squares) and run the repo tools: `python3 tools/calibration/camera_intrinsics.py --camera top` (or `--camera bottom` for the downward camera), then `python3 tools/calibration/camera_mount.py --camera top --board-x <m>`. Procedure, pass criteria and the lines to paste: `docs/bringup/BRINGUP_GUIDE.md` section (k2) (also the Calibration tab of the tuning GUI). Set `intrinsics_file` / `down_intrinsics_file` of `lane_estimator_node` to the saved YAML (empty = off). Tested on synthetic images and in the simulator only, never on a real camera.
2. Measure (or take from `camera_mount.py`) the physical mount `(x, z, pitch)` relative to `base_link` and set `camera_x`, `camera_z`, `camera_pitch` (and `camera_hfov`, `camera_width_px`, `camera_height_px`, `camera_focal_px`) in `robot_geometry.yaml`. The URDF reads them from there.

## 4. LiDAR Yaw Offset (`lidar_link` Alignment)
1. Point the rover straight at a flat wall `2.0 m` ahead (`x = +2.0 m` in `base_link`).
2. Inspect `/scan` at the minimum range. If the angle is not zero (`delta_yaw`), correct the `lidar_joint` yaw in `src/igvc_description/urdf/rover.urdf.xacro`. (An earlier version named a `laser_yaw_offset` parameter: no such parameter exists in `src/`.)

## 5. BNO085 Tare
1. Keep the rover stationary for 3 s after power-up on flat ground so the gyro bias settles.
2. Verify `/imu/data` reports about 0 roll/pitch and a stable yaw. The firmware default is the standard Rotation Vector (`IMU_USE_GAME_ROTATION_VECTOR 0`, uses the magnetometer); with the Game Rotation Vector (`1`) expect yaw drift. The 0.5 deg/min figure is a datasheet-class number, NOT measured on this rover.
3. Record the initial yaw offset `yaw_0` at the start gate if the starting heading is referenced to arena `+X` (`start_yaw` parameter of `pose_estimator_node`).
