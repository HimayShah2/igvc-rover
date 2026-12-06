# First power-on and PoC test procedure

Do the steps IN ORDER. Stop at the first failure. Nothing in this file was run on the real rover (no hardware when written).
Every value that the repo does not confirm is marked ASSUMED.

Related: [tuning guide](../REAL_ROVER_TUNING_GUIDE.md) (values to measure), [wiring harness](../bringup/WIRING_HARNESS.md), [Mega protocol](../mega_protocol.md), [calibration](../../tools/bringup/CALIBRATION.md).

Setup for every terminal:
```bash
source /opt/ros/jazzy/setup.bash && source ~/igvc-rover/install/setup.bash
export ROS_DOMAIN_ID=10      # ASSUMED value, same on every machine
```
Exit codes of all scripts in `tools/real/`: 0 = PASS, 1 = FAIL, 2 = inconclusive.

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
   Expected: `PASS  /imu/data: ~100 Hz`, `PASS  /battery_voltage: ~5 Hz`, exit 0.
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
3. Press the hardware switch while no script runs: `ros2 topic echo /encoder_state --field estop` must show `true`. Release it, then clear the latch with a true to false edge. A single `false` does NOT clear it: the bridge sends the clear frame only on a true to false edge. Publish `true`, then `false`: `ros2 topic pub -t 1 -w 1 /estop std_msgs/msg/Bool "{data: true}"`, then `ros2 topic pub -t 1 -w 1 /estop std_msgs/msg/Bool "{data: false}"`. `/encoder_state` `estop` must then go `false`, and only if the pin reads healthy (50 ms).
4. Exit 2 means no `/encoder_state` (bridge not running or the Mega is silent). Exit 1 with "stays True": the switch is open or pin 30 is not at GND.
ASSUMED: the Mega reports its latch in the `estop` field of frame `0x01` (the firmware source has `estop_active` in that packet). Not seen on a board.

## 4. LiDAR

```bash
python3 tools/real/check_topic_rates.py --window 5 --only /scan
```
Expected: `PASS  /scan: ~10 Hz`. If it fails: `ls -l /dev/ttyRPLIDAR`, baud 460800 (C1/R2; A1 is 115200, A2 256000, see `rover_params.yaml`). With no device, `sllidar_node` logs `Error, unexpected error, code: 80008004` and is restarted every 2 s. That is the SDK message for a missing port.
Mounting yaw and field of view: [calibration](../../tools/bringup/CALIBRATION.md). The planner assumes a partial 160 degree field of view (CLAUDE.md section 4.C).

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

## 6. Teleop (wheels off the ground, then on the floor)

Use the drivers only (`bench.launch.py`). Do NOT run teleop together with the full stack: both publish `/cmd_vel`.
```bash
ros2 launch igvc_bringup teleop.launch.py
```
Hold LB (enable). Expected: wheels turn, left stick forward = all wheels forward; yaw stick left = left side slower. If a side is reversed: [tuning guide section 3a](../REAL_ROVER_TUNING_GUIDE.md). Release LB or pull the USB cable: the motors must stop within 0.5 s (watchdog; not verified on a board). Gamepad button numbers (4 = LB, 5 = RB) are ASSUMED for your gamepad.
Then calibrate: [tuning guide sections 1 to 8](../REAL_ROVER_TUNING_GUIDE.md) (geometry, battery, motors, IMU, flow, `icr_x`, LiDAR).

## 7. Full stack, no motion test

Stop `bench.launch.py` and teleop. Wheels off the ground.
```bash
ros2 launch igvc_bringup rover_bringup.launch.py
```
Expected nodes: `serial_bridge_node`, `sllidar_node`, `camera_node`, `lidar_obstacle_node`, `dynamic_obstacle_node`, `pose_estimator_node`, `checkpoint_correction_node`, `slip_detector_node`, `occupancy_grid_mapping_node`, `lane_estimator_node`, `local_planner_node`, `task_state_machine_node`, plus `robot_state_publisher` and `joint_state_publisher`.
Check: `ros2 node list`, `ros2 topic hz /pose` (50 Hz), `ros2 topic echo /pose --once`.
The wheels will spin: the state machine drives to waypoint 1. Press E-stop to stop.

## 8. Route for the venue

The state machine reads its waypoints from the parameter `route_file` (YAML `waypoints: [[x, y, "name"], ...]`) or `waypoints_json`. `rover_bringup.launch.py` has no argument for it. Put the parameter into a copy of `rover_params.yaml`:
```yaml
task_state_machine_node:
  ros__parameters:
    route_file: "/home/pi/igvc-rover/src/igvc_bringup/config/poc_routes/poc_bench_1.yaml"
```
Start with `params_file:=/path/to/copy.yaml`. The `poc_bench_*` routes are made for the simulated maps. For the test field, write your own route from measured positions (ASSUMED workflow: the route-file parameter was read in the code, not run on a rover). The checkpoint map is `src/igvc_bringup/config/checkpoint_map.yaml`; landmark maps are `landmark_map.yaml` and `poc_routes/*_landmarks.yaml`.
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

## 10. Not yet run on the rover

Everything above. The scripts were tested only without hardware (they exit 1 or 2). Values that need the rover: all rates, E-stop round trip, watchdog time, all PoC results.
