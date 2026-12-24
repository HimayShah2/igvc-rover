# First power-on and PoC test procedure

Do the steps IN ORDER. Stop at the first failure. Nothing in this file was run on the real rover (no hardware when written). The check scripts and the launch were run only on a development PC without the rover.
Every value that the repo does not confirm is marked ASSUMED.

Related: [tuning guide](../REAL_ROVER_TUNING_GUIDE.md) (values to measure), [wiring harness](../bringup/WIRING_HARNESS.md), [Mega protocol](../mega_protocol.md), [calibration](../../tools/bringup/CALIBRATION.md).

Setup for every terminal:
```bash
source /opt/ros/jazzy/setup.bash && source ~/igvc-rover/install/setup.bash
export ROS_DOMAIN_ID=10      # ASSUMED value, same on every machine
```
Exit codes of the scripts in `tools/real/`: 0 = PASS, 1 = FAIL, 2 = inconclusive (`check_serial_ports.py`: 2 = bad arguments). `check_topic_rates.py` prints the measured rate and the minimum it needs (about 80 % of nominal: /scan 8 Hz, /imu/data 80 Hz, /battery_voltage 4 Hz, /camera/image_raw 10 Hz, /vo_speed 5 Hz; ASSUMED margin).

## 0. Safety

* A second person holds the hardware E-stop switch during every test.
* Steps 1 to 6: wheels OFF the ground (blocks under the chassis).
* The full stack (`rover_bringup.launch.py`) drives alone once `/pose` exists. Use it only from step 7.

## 1. Hardware E-stop and wiring (power off, then on)

1. Check the E-stop switch: normally closed, between Mega pin 30 and GND ([wiring harness](../bringup/WIRING_HARNESS.md)). With no switch the Mega stays in E-stop (firmware README).
2. Power the Mega from USB only (motor battery OFF). Plug the LiDAR into the Pi.
3. Command:
   ```bash
   python3 tools/real/check_serial_ports.py
   ```
   Expected: `PASS  Mega: /dev/ttyMEGA -> ...` and `PASS  RPLiDAR: /dev/ttyRPLIDAR -> ...`, exit 0.
   If it fails: install the udev rules and join group `dialout` ([DEPLOY.md](DEPLOY.md) section 3). Unplug and replug. Read the IDs with `udevadm info`.

## 2. Bridge, IMU and battery voltage

1. Start only the drivers (no autonomy, nothing drives):
   ```bash
   ros2 launch tools/bringup/bench.launch.py
   ```
   Expected: `serial_bridge_node` connects to the Mega; `sllidar_node` starts. If the Mega port is missing you see a warning "Could not open Arduino Mega port" and the node retries. Fix the cable or udev, not the code.
2. In another terminal:
   ```bash
   python3 tools/real/check_topic_rates.py --window 5 --only /imu/data /battery_voltage
   ```
   Expected: `PASS  /imu/data: <rate> Hz (minimum 80.0 Hz)` (nominal 100 Hz) and `PASS  /battery_voltage: <rate> Hz (minimum 4.0 Hz)` (nominal 5 Hz), exit 0.
   If `/imu/data` fails: BNO085 wiring on Mega SDA 20 / SCL 21, address `0x4A` or `0x4B`; 5 V tolerance of the breakout (UNVERIFIED in CLAUDE.md). The Mega does not send IMU frames when the BNO085 is silent for more than 100 ms.
   If `/battery_voltage` fails: the divider on pin A1. The ratio 4.0 is a placeholder until you measure it ([tuning guide section 2](../REAL_ROVER_TUNING_GUIDE.md)). Compare `ros2 topic echo /battery_voltage --once` with a multimeter.
3. Heading check: `ros2 topic echo /imu/data --once`. Turn the rover by hand 90 degrees to the left. Yaw must increase (REP 103).

## 3. E-stop round trip (wheels off the ground)

1. Motor battery ON, E-stop switch released. `bench.launch.py` still running.
2. Command:
   ```bash
   python3 tools/real/check_estop.py
   ```
   Expected: `PASS start state`, `PASS latch`, `PASS clear`, exit 0. The script ends with `/estop` = False.
3. Hardware E-stop to `/estop` (merge rule of `serial_bridge_node`, 2026-12-08, unit tests and simulator only): press the hardware switch while no script runs. The Mega reports the latch in frame `0x01`, and the bridge publishes `/estop` = True itself (re-sent at 2 Hz while latched). Check: `ros2 topic echo /estop --once` and `ros2 topic echo /encoder_state --field estop` show `true`; the motors stop.
   Clear procedure: (a) find and remove the cause; (b) release the switch (the pin must read healthy for 50 ms); (c) publish a clear: `ros2 topic pub -t 1 -w 1 /estop std_msgs/msg/Bool "{data: false}"`. The bridge sends the clear frame, the Mega unlatches, and `/estop` then goes `false`. A `false` sent while the switch is still pressed is ignored (the bridge sets `/estop` True again at once): a software command can never lift the hardware latch. A software latch (`/estop` True published by a GUI or a script) needs the same `false` to clear it.
ASSUMED: the Mega reports its latch in the `estop` field of frame `0x01` (the firmware source has `estop_active` in that packet). Not seen on a board.

## 4. LiDAR

```bash
python3 tools/real/check_topic_rates.py --window 5 --only /scan
```
Expected: `PASS  /scan: <rate> Hz (minimum 8.0 Hz)` (nominal 10 Hz). With no LiDAR the script prints `FAIL  /scan: no messages` (exit 1; seen on the development PC). If it fails: `ls -l /dev/ttyRPLIDAR`, baud 460800 (C1/R2; A1 is 115200, A2 256000, see `rover_params.yaml`). With no device, `sllidar_node` logs `Error, unexpected error, code: 80008004` and is restarted every 2 s. That is the SDK message for a missing port.
Mounting yaw and field of view: [calibration](../../tools/bringup/CALIBRATION.md). The LiDAR sees 230 degrees (`lidar_fov_deg`); the planner memory uses it (CLAUDE.md section 4.C).

## 5. Camera and flow sensor (when fitted)

* Camera: not bought yet. With a driver that publishes `/camera/image_raw`:
  ```bash
  python3 tools/real/check_topic_rates.py --window 5 --only /camera/image_raw
  ```
  Expected: at least 10 Hz (nominal 15 to 30 Hz). For `camera_ros`: `ros2 launch igvc_bringup sensors.launch.py enable_camera_driver:=true` (ASSUMED to work: not run).
* Flow sensor MTF-02P (`/vo_speed`): there is NO separate driver package. `serial_bridge_node` publishes `/vo_speed` from Mega frame `0x04` when its parameter `enable_flow_vo` is true (default false). Baud, level shifter, axis signs are not verified ([firmware README](../../firmware/mega_controller/README.md)). Check:
  ```bash
  python3 tools/real/check_topic_rates.py --window 5 --only /vo_speed
  ```
  Then follow [tuning guide section 5](../REAL_ROVER_TUNING_GUIDE.md). Without the flow sensor, leave it off: `speed_source:=flow` then uses the motor model and the IMU.

### 5b. Switches that are OFF by default, and how to turn them on

| Switch | Default | Turn on | Needs first |
|---|---|---|---|
| `arm_enabled` | `false` | `arm_enabled:=true` | the arm fitted and wired; arm servos on their own 6-7.4 V rail. The PoC runs without the arm |
| `movers_enabled` | `true` (rover) | `movers_enabled:=false` switches it off | default on since 2026-12-23 (owner). The mover logic was tested in the simulator (blocks 2 and 2b) only; nothing tested on the real rover |
| `down_camera` | `false` | `down_camera:=true` | the bottom USB webcam, udev alias `/dev/video_down`, `ros-jazzy-v4l2-camera` ([DEPLOY.md section 3b](DEPLOY.md)); calibrate it (section 5c) |
| `top_camera_usb` | `false` | `top_camera_usb:=true` (and leave `enable_camera_driver` false) | top USB webcam, alias `/dev/video_top` (DEPLOY.md section 3b) |
| `compress_camera` | `true` | `compress_camera:=false` to turn it off | `ros-jazzy-image-transport-plugins` |
| `enable_flow_vo` | `false` (node parameter of `serial_bridge_node`, no launch argument) | add `enable_flow_vo: true` to `src/igvc_bringup/config/rover_params.yaml` (the `ros__parameters` block that holds `port`), rebuild is not needed with `--symlink-install`, restart the launch | MTF-02P on a Mega UART, Mega frame `0x04`; axis signs, baud and level shifter are NOT verified; then `check_topic_rates.py --only /vo_speed` |
| `scan_match_enabled` | `false` | `scan_match_enabled:=true landmark_map:=/path/map.yaml` | a surveyed `landmark_map` of the real venue ([ROUTE_AND_MAP.md](ROUTE_AND_MAP.md)). `landmark_map.yaml` here is an empty template. Since 2026-12-07 `fix_gate.py` refuses a fix that jumps more than 0.35 m unless 3 fixes in a row agree (then it applies it in steps of at most 0.25 m); the gate was tested in the simulator and in unit tests only. It reduces the harm of a wrong match; it does not replace a correct map |
| `require_route` | `true` (fixed in `rover_bringup.launch.py`) | give `route_file:=...` | no route = ERROR, IDLE, zero `/cmd_vel` |

## 5c. Camera calibration (once per camera, after mounting; the mount must not move afterwards)

Calibration scripts exist in `tools/calibration/` and were run on simulator images only. They were NEVER run on a real camera. The numbers in `robot_geometry.yaml` (focal length, mount height, pitch) are simulator values (UNMEASURED).
1. Print the checkerboard: `docs/bringup/checkerboard_9x6_25mm.pdf` (9 x 6 inner corners, 25 mm squares). Print at 100 % scale, no "fit to page". Measure one square with a ruler: it must be 25 mm. Glue the sheet on a flat, stiff board.
2. Intrinsics (lens, per camera; start the camera driver first):
   ```bash
   python3 tools/calibration/camera_intrinsics.py --camera top      # /camera/image_raw
   python3 tools/calibration/camera_intrinsics.py --camera bottom   # /camera_down/image_raw
   ```
   Hold the board, move it near and far, tilted. It keeps sharp, different views and writes `src/igvc_description/config/camera_<top|bottom>_intrinsics.yaml`. Exit 0 = saved. Set the parameter `intrinsics_file` (top camera) or `down_intrinsics_file` (bottom camera), both on `lane_estimator_node`, to the full path of the file, restart that node. Only the lane projection reads them: `camera_node` (signs, lights, QR) does not use the file. Calibrate at the image size the camera runs at (640x360).
3. Mount (height, pitch, roll, yaw; rover on a flat floor, board flat on the floor in front):
   ```bash
   python3 tools/calibration/camera_mount.py --camera bottom --board-x 1.20
   python3 tools/calibration/camera_mount.py --camera top --board-x 2.00
   ```
   `--board-x` is the distance from the wheel axle centre (base_link, on the ground) to the middle of the corner grid, in metres (`--board-y` for a sideways offset, + = left). Exit 0 = ground error under 2 cm. Put the printed values into `robot_geometry.yaml` and the matching node parameters (`camera_z_m`, `camera_pitch_rad`, and so on), and measure the real mount height with a tape.
4. The same scripts run from the tuning GUI: Calibration tab (Mode A, laptop), one button per script, with the confirmation dialog and "Apply to parameter" ([TUNING_GUI.md](../bringup/TUNING_GUI.md)).

## 5d. Sign and light colour thresholds (tune on the real signs, in the real light)

The sign and traffic-light detector uses colour masks (HSV) with floors that were fitted to simulator renders (UNMEASURED on a real camera). Real signs under the sun, in shade and in a hall look different. Tune in the tuning GUI (Parameters tab, node `camera_node`, with the Camera tab showing `/camera/image_annotated/compressed`; `sign_annotate_rejects` draws rejected candidates):
* `sign_red_min_val` (default 30): V floor of the red mask. Raise it if dark red objects or shadows give false STOP signs; lower it if a real STOP face in shade is missed.
* `sign_min_px` (14), `sign_min_dist_m` (0.3), `sign_max_dist_m` (8.0): size and range limits of a sign.
* `sign_height_min_m` / `sign_height_max_m` (0.05 / 2.2): the real height range of your sign poles.
* `light_min_sat` / `light_min_val` (100 / 100), `light_housing_dark_v` (110), `light_housing_dark_frac` (0.55), `light_slot_check`: traffic-light lamp colour and housing check.
Procedure: hold each real sign at 1, 3 and 6 m, at three angles, in the real light. Note the detections on the Camera tab. Change one value, repeat. Save with Profiles > Export to config. Test D in section 9 is the pass check. Parameters are read at start: restart `camera_node` after a change from a file.
Camera exposure: lock exposure and white balance on the webcam if the driver allows (`v4l2-ctl -d /dev/video_top --set-ctrl=auto_exposure=1`, control names differ per camera: list them with `v4l2-ctl -d /dev/video_top -l`).

## 6. Teleop (wheels off the ground, then on the floor)

Use the drivers only (`bench.launch.py`). Do NOT run teleop together with the full stack: both publish `/cmd_vel`.
```bash
ros2 launch igvc_bringup teleop.launch.py
```
Hold LB (enable). `teleop.launch.py` sets scale 1.0 m/s linear, 1.5 m/s with RB (turbo) and 1.0 rad/s yaw. The rover's top speed is about 0.63 m/s (60 RPM, r 0.10 m), so full stick saturates the motors: push the stick gently. Expected: wheels turn, left stick forward = all wheels forward; yaw = the stick on axis 3 (the right stick horizontal on a typical gamepad; ASSUMED): left = left side slower. If a side is reversed: [tuning guide section 3a](../REAL_ROVER_TUNING_GUIDE.md). Release LB or pull the USB cable: the motors must stop within 0.5 s (watchdog; not verified on a board). Gamepad button numbers (4 = LB, 5 = RB) are ASSUMED for your gamepad.
Then calibrate: [tuning guide sections 1 to 8](../REAL_ROVER_TUNING_GUIDE.md) (geometry, battery, motors, IMU, flow, `icr_x`, LiDAR).

## 7. Full stack, no motion test

Stop `bench.launch.py` and teleop. Wheels off the ground.
```bash
ros2 launch igvc_bringup rover_bringup.launch.py route_file:=/home/pi/routes/venue_a.yaml
```
With NO `route_file` the wheels do not move (state machine IDLE, ERROR in the log): that is the safe test of the launch itself.
Expected nodes (13 started in the 2026-12-06 launch run on the development PC with `enable_lidar:=false`, so with the LiDAR driver there are 14): `serial_bridge_node`, `sllidar_node`, `camera_node`, `camera_annotated_compress` (`republish`), `lidar_obstacle_node`, `dynamic_obstacle_node`, `pose_estimator_node`, `checkpoint_correction_node`, `slip_detector_node`, `occupancy_grid_mapping_node`, `lane_estimator_node`, `local_planner_node`, `task_state_machine_node`, plus `robot_state_publisher` and `joint_state_publisher`.
Check: `ros2 node list`, `ros2 topic hz /pose` (50 Hz), `ros2 topic echo /pose --once`.
With a route file the wheels will spin: the state machine drives to waypoint 1 once `/pose` exists. Press E-stop to stop.

## 8. Route for the venue

The state machine has NO built-in route on this branch (`require_route: true`). Without a route it logs an ERROR and stays IDLE. Write the route and pass it: see [ROUTE_AND_MAP.md](ROUTE_AND_MAP.md).
```bash
ros2 launch igvc_bringup rover_bringup.launch.py route_file:=/home/pi/routes/venue_a.yaml
```
The LiDAR landmark fix is off (`scan_match_enabled` false) and `landmark_map.yaml` is an empty template until you survey the venue (same document). Without the fix the pose drifts; nothing corrects it during a run.
Odometry origin: the rover starts at the origin of the route with the IMU yaw zero. Put it there before launch.

## 9. PoC tests on the floor

Mark the floor with a tape measure. One person at the E-stop. Use a low speed first: set `/speed_limit` with `ros2 topic pub --once /speed_limit std_msgs/msg/Float32 "{data: 0.3}"` (the state machine may overwrite it at a STOP or speed sign).
Record every result in the table at the end of the [tuning guide](../REAL_ROVER_TUNING_GUIDE.md).

| Test | Run | Expected | If it fails |
|---|---|---|---|
| A. Straight run and accurate stop | Route: (0,0) to (10,0), last waypoint at 10 m. Launch full stack. Measure the stop point | Stop error under 0.15 m ([tuning guide section 13](../REAL_ROVER_TUNING_GUIDE.md)); path within the lane | Calibrate `wheel_radius`, motor model (sections 1 to 3), flow `flow_scale_init` (section 5), `icr_x` (section 6). Check `ros2 topic echo /pose`. The speed has no encoder: the motor model and the flow sensor give it |
| B. Ramp and terrain | Route over the ramp. Watch `/slip_ratio` | No stall, no slide-out, runs on after the ramp | Raise motor power headroom; check the battery voltage under load; lower the speed with `/speed_limit`. High slip makes the stack cautious |
| C. Static obstacle avoid and resume | Place a cone (or box) in the lane. Check `ros2 topic echo /obstacle_list --once` | Passes without touching the cone or the tape; returns to the lane centre | `/scan` rate and mounting yaw (step 4); footprint and margin values in the planner ([tuning guide section 11](../REAL_ROVER_TUNING_GUIDE.md)). Use the E-stop early |
| D. Traffic signs | Show a STOP sign and a speed sign to the camera | Correct action within 1 m of the sign (tuning guide section 13). `ros2 topic echo /speed_limit` | Camera exposure and mounting ([section 9](../REAL_ROVER_TUNING_GUIDE.md)); `/camera/image_raw` rate (step 5) |
| E. Parking | Route ends in a bay; target heading comes on `/target_heading` | Position error under 0.15 m, heading error under 5 degrees | IMU yaw offset (step 2 and tuning guide section 4); stop accuracy (test A) |

Stop everything: press the E-stop, then `Ctrl+C` the launch. Only stop processes that you started.

## 10. New parameters from the poc-final merge (2026-12-08)

All were developed and tested in the simulator and in unit tests (`tests/`). None ran on the rover.
* `checkpoint_correction_node`: `scan_match_max_jump_m` 0.35, `scan_match_confirm_k` 3, `scan_match_confirm_tol_m` 0.25, `scan_match_max_step_m` 0.25 (the `fix_gate.py` gate), `scan_match_ambig_ratio` 0.8, `scan_match_one_axis_max_m` 0.6, `scan_match_one_axis_min_eig` 40, `scan_match_max_tilt_deg` 2.5, `scan_match_max_gyro` 0.3 rad/s. They only matter when `scan_match_enabled:=true`.
* `camera_node`: `sign_*` and `light_*` colour and size limits (section 5d), `sign_idle_every_n`, `sign_stage1_scale`, `lane_enabled`.
* `lane_estimator_node`: `intrinsics_file`, `down_intrinsics_file`; down-camera lane geometry.
* `serial_bridge_node`: the E-stop merge rule (section 3), `enable_flow_vo`.
* Planner: lane-exit logic and ramp-zone handling of the camera lane pull. Fitted to simulator ramps.
Every value fitted in the simulator is UNMEASURED on the rover and needs a floor check.

## 11. Not yet run on the rover

Everything above. The scripts were tested only without hardware (they exit 1 or 2). Values that need the rover: all rates, E-stop round trip, watchdog time, all PoC results.
