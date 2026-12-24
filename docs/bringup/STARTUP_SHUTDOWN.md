# Startup and Shutdown (daily procedure)

Two modes: (A) simulation on the development PC, (B) the real rover. Read the mode you need.

**Status.** Part A is taken from `docs/COMMANDS.md`, `docs/VISUAL_SIMULATION_GUIDE.md` and the launch files. Part B was NEVER run on the rover. Part B is built from the bring-up guide, the real-rover documents, the firmware and the code. The power-on and shutdown ORDER in B is a derived procedure: it is marked **ASSUMED** where the repo does not state it.

Related: [guide index](README.md), [bring-up guide](BRINGUP_GUIDE.md) (first power-on tests, E-stop details, safety), [dev PC setup](SETUP_DEV_PC.md), [Pi setup](SETUP_RASPBERRY_PI.md), [wiring](WIRING_HARNESS.md).

---

# A. Simulation (development PC)

## A.1 Start

Every new terminal:

```bash
cd ~/igvc-rover-master
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

Check that no other simulation runs on this PC (two simulations on one ROS domain mix their data): see A.3.

| Goal | Command |
|---|---|
| Gazebo window + full autonomy stack | `ros2 launch igvc_simulation simulation.launch.py` |
| Same, no window | `ros2 launch igvc_simulation simulation.launch.py gui:=false` |
| Only Gazebo + bridges (no autonomy) | `ros2 launch igvc_simulation simulation.launch.py start_stack:=false` |
| With RViz | `ros2 launch igvc_simulation simulation.launch.py rviz:=true` |
| RViz cockpit demo | `ros2 launch igvc_simulation visual_simulation.launch.py` (`cockpit:=true` adds the OpenCV window) |
| Start at a stage | `./tools/run_gazebo_gui.sh stage1` (`--no-stack`, `--visual`, `--cockpit`, `--software-gl`) |

Arguments of `simulation.launch.py` (from `--show-args`, defaults in brackets): `gui` (true), `start_stack` (true), `world_file`, `rviz` (false), `sim_flow` (true), `arm_enabled` (false), `movers_enabled` (false), `use_camera_speed` (false), `compress_camera` (false: the JPEG copy `/camera/image_annotated/compressed` is off in the simulator), `camera_jpeg_quality` (80).

`task_state_machine_node` IS part of the stack (`start_stack:=true`, the default), so the full mission starts with the launch. With `start_stack:=false` only Gazebo and the bridges run; to start the mission node alone on top of that (`docs/COMMANDS.md` section 4):

```bash
ros2 run igvc_planning task_state_machine_node --ros-args -p use_sim_time:=true
```

Do not use `ROS_DOMAIN_ID=43` for a manual run: the automatic tests use it.

## A.2 What healthy looks like

Open a second terminal (source both setup files):

```bash
ros2 node list
ros2 topic hz /scan
ros2 topic hz /pose
ros2 topic echo /pose --once
```

Expected rates, from the frozen table in `CLAUDE.md` section 3. Not re-measured in this task.

| Topic | Rate | Note |
|---|---|---|
| `/scan` | 10 Hz | LiDAR |
| `/imu/data` | 100 Hz | |
| `/pose` | 50 Hz | exists once the pose estimator runs |
| `/obstacle_list` | 10 Hz | |
| `/slip_ratio` | 10 Hz | |
| `/cmd_vel` | 10 to 20 Hz | planner output |
| `/camera/image_raw` | 15 to 30 Hz | |
| `/vo_speed` | per sample | only with `sim_flow` true |

Drive by hand only when no planner publishes `/cmd_vel` (two publishers fight):

```bash
ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}, angular: {z: 0.0}}"
```

Use `--rate`, never `--once`: the firmware (and the sim bridge) stop the motors 500 ms after the last `/cmd_vel`.

## A.3 Stop cleanly

1. `Ctrl+C` in the terminal that runs the launch. Wait for it to return (up to about 10 s).
2. Check what is left (`docs/COMMANDS.md` section 9):

```bash
ps -eo pid,pgid,etimes,args | grep -E "gz sim|ros2 launch|igvc_|_node" | grep -v grep
```

3. Stop each leftover with its PID:

```bash
kill -INT <PID>
```

4. If it is still there after 10 s: `kill -TERM <PID>`.

Never use `pkill` or `killall`. They can kill processes you need, and on the real rover they can kill the robot stack.

The stage and mission scripts (`tools/validation/robust/*.py`) start and stop their own Gazebo and tear it down on `SIGINT` and `SIGTERM`. Do not start a manual simulation next to them (one Gazebo at a time). Stop a script with `Ctrl+C`.

---

# B. Real rover

**Rules for every run** (bring-up guide section 12.1): two people, one holds the E-stop. First runs with the wheels off the ground. Speed cap `/speed_limit` 0.3 m/s until the stopping distance is measured. No `pkill`/`killall`. The full stack DRIVES BY ITSELF as soon as `/pose` exists (the state machine takes the first waypoint).

For the PoC: no arm (`arm_enabled` false, servos unpowered), speed from flow + IMU (`speed_source:=flow`), first floor runs with `scan_match_enabled` false.

## B.1 Before power

Go through the pre-run checklist (bring-up guide section 12.2). Short form:
* Battery 12.8 V or more at rest. Main fuse removed until the wiring check is done. No loose wire.
* E-stop switch fitted, normally closed. **Press it now.** Start with the E-stop pressed.
* Wheels off the ground (first runs), clear floor, person at the E-stop.
* Route file and start pose decided. The rover sits at the route origin with the IMU yaw zero (`docs/real_rover/BRINGUP_AND_TEST.md` section 8).

## B.2 Power-on order (ASSUMED order, derived from the wiring)

1. E-stop pressed.
2. Fit the main fuse. Close the master switch. The bus, the two motor drivers and (if fitted) the servo buck come up. The Pi has its own battery shield: switch it on separately. The Mega is powered over the USB cable from the Pi, so it starts when the Pi starts.
3. Check the rails with a multimeter the first times: bus 12.2 to 13.2 V, driver `VCC` 12.2 to 13.2 V on both drivers (check the polarity first: the drivers have no reverse protection), the `5V` pin of the left driver about 5 V (UNVERIFIED), Pi 5.1 V from its shield (bring-up guide section 10 step b).
4. Wait for the Pi to boot (boot time not documented). Log in with SSH.
5. Check the serial devices: `ls -l /dev/ttyMEGA /dev/ttyRPLIDAR`.
6. Drive rail: the battery power stays live on the modules. The E-stop is a hardware drive disable (**ASSUMED** wiring): while it is pressed, the `SLP` pins of both MD20Amp drivers are low and the drivers sleep (UNVERIFIED: needs an `SLP` pin on the board; fallback: a relay in the battery feed). The Mega also holds the motors at zero while pin 30 is HIGH. A real power cut (one relay in the BUS+ feed) is only an option if the rulebook needs it (UNVERIFIED).

## B.3 Launch

Every terminal on the Pi (use your workspace path: `DEPLOY.md` uses `~/igvc-rover`):

```bash
source /opt/ros/jazzy/setup.bash
source ~/igvc-rover/install/setup.bash
export ROS_DOMAIN_ID=10        # ASSUMED value. The same on every machine
```

### B.3.1 Drivers only (bench, nothing drives)

```bash
ros2 launch tools/bringup/bench.launch.py
```

Arguments: `params_file`, `imu_source` (bno08x_driver since 2026-12-15; was serial), `mega_port` (/dev/ttyMEGA), `lidar_port` (/dev/ttyRPLIDAR), `enable_lidar` (true), `enable_camera` (false). Use it for bring-up steps (c) to (j) of the guide.

### B.3.2 Full stack

Prepare a params COPY once (the launch reads parameters only at start; `ros2 param set` does not change the bridge flags):

```bash
cp src/igvc_bringup/config/rover_params.yaml ~/rover_params_field.yaml
```

Append sections to the copy as needed. Names are read from the code:

```yaml
checkpoint_correction_node:
  ros__parameters:
    scan_match_enabled: false      # the landmark map is the SIMULATOR arena; false for the first floor runs
task_state_machine_node:
  ros__parameters:
    route_file: "/home/<user>/routes/venue.yaml"   # real-rover branch: no poc_bench routes; write your own from measured positions (docs/real_rover/ROUTE_AND_MAP.md)
serial_bridge_node:
  ros__parameters:
    enable_flow_vo: true           # only when the MTF-02P is wired. Default false
```

`task_state_machine_node` has `require_route` default `false` on master: with no `route_file` it drives the built-in SIMULATOR arena course. Add `require_route: true` to its section so that a missing route gives an ERROR and the node stays IDLE (the `real-rover` branch sets it).

Start:

```bash
ros2 launch igvc_bringup rover_bringup.launch.py params_file:=$HOME/rover_params_field.yaml \
    route_file:=$HOME/routes/venue.yaml top_camera_usb:=true down_camera:=true
```

| Argument | Default | PoC use |
|---|---|---|
| `arm_enabled` | `false` | keep `false` (owner decision: PoC without the arm) |
| `movers_enabled` | `true` | default since 2026-12-23 (owner). `false` switches the movers off: nothing is a mover; `dynamic_obstacle_node` is not started, `local_planner_node` and `task_state_machine_node` ignore `/dynamic_obstacles`, every obstacle is an ordinary LiDAR-memory obstacle |
| `speed_source` | `flow` | `flow` (default) or `fused`. `encoders` is NOT valid: the node raises an error |
| `imu_source` | `bno08x_driver` | BNO085 on the Pi I2C (game rotation vector), the only `/imu/data` publisher. Others: `i2c`, `serial` (Mega firmware with `IMU_ENABLE 1`) |
| `use_battery_voltage` | `false` | `true` only after you measured the divider ratio |
| `use_camera_speed` | `false` | keep `false` when the flow sensor publishes `/vo_speed` (one publisher only) |
| `params_file` | `rover_params.yaml` of the package | your copy |
| `checkpoint_file` | `checkpoint_map.yaml` | not used since the QR pose correction was removed |
| `route_file` | empty | the venue route. On `real-rover` it is required: without it the rover stays IDLE |
| `top_camera_usb` / `top_camera_device` | `false` / `/dev/video_top` | `true` for the USB top webcam (signs, lights, QR). Needs `ros-jazzy-v4l2-camera`: if it is missing, the whole launch stops |
| `lane_enabled` | `false` | `true` = all lane / tape logic (lane_estimator_node, planner lane cue, tape map and wall). 2026 map has no painted line: leave `false`. Added 2026-12-15 |
| `map_file` | empty (off) | venue map for the planner: hard boundary + soft walls (`tools/real/routes/competition_2026_map.yaml`) |
| `zone_detect` | `false` | bottom camera for zone edges only (NAV STOP / PARK stop point); NEEDS OWNER OK |
| `down_camera` / `down_camera_device` | `false` / `/dev/video_down` | `true` when the bottom webcam (lane) is fitted and calibrated |
| `scan_match_enabled` / `landmark_map` | `false` / empty template | LiDAR landmark fix: only after a survey of the venue |

`rover_bringup.launch.py --show-args` also lists the arguments of the included launch files: `use_sim_time` (false), `enable_lidar` (true), `enable_camera_driver` (false, CSI camera only), `compress_camera` (true: the real rover publishes `/camera/image_annotated/compressed` by default), `camera_jpeg_quality` (80), `rviz`, `with_arm` and `with_down_camera`. `rviz` is listed but has no effect: the launch passes `rviz:=false` to the model launch and starts no `rviz2`. `with_arm` and `with_down_camera` follow `arm_enabled` and `down_camera`. `enable_flow_vo` is NOT a launch argument: put it in the params copy. Run `ros2 launch igvc_bringup rover_bringup.launch.py --show-args` to see the real list.

Expected log line: `Connected to Arduino Mega on /dev/ttyMEGA`. Expected nodes (seen in a probe start on 2026-12-08, see `docs/real_rover/LAUNCH_TREE.md` on the `real-rover` branch): `serial_bridge_node`, `sllidar_node`, `camera_node`, `republish` (camera_annotated_compress), `lidar_obstacle_node`, `pose_estimator_node`, `checkpoint_correction_node`, `slip_detector_node`, `occupancy_grid_mapping_node`, `local_planner_node`, `task_state_machine_node`, `robot_state_publisher`, `joint_state_publisher` (13 since 2026-12-15 with `lane_enabled` false; `lane_estimator_node` adds a 14th with `lane_enabled:=true`). `dynamic_obstacle_node` starts only with `movers_enabled:=true`. With both USB cameras add the two `v4l2_camera_node` drivers and `camera_down_compress` (17).

The speed cap for first runs (state machine may overwrite it at a STOP or speed sign):

```bash
ros2 topic pub --once /speed_limit std_msgs/msg/Float32 "{data: 0.3}"
```

## B.4 What healthy looks like

Frozen topics only (`CLAUDE.md` section 3). Check with the real-rover script on its branch: `python3 tools/real/check_topic_rates.py --window 5 --only /imu/data /scan` (exit 0 = pass), or by hand with `ros2 topic hz`.

| Topic | Expected | Pass line (bring-up guide) |
|---|---|---|
| `/encoder_state` | about 50 Hz, `ticks` all 0, `seq` rising | step (c) |
| `/imu/data` | about 100 Hz (a 2026-11-29 commit message claims 50 to 70 Hz on a board, not verified; script minimum 80 Hz) | step (e) |
| `/battery_voltage` | about 5 Hz, within 0.1 V of the multimeter | step (e) |
| `/scan` | about 10 Hz | step (f) |
| `/vo_speed` | at least 5 Hz, at most 25 Hz (flow on); `z` above 0.3 on the floor | step (g) |
| `/camera/image_raw` | 15 to 30 Hz nominal, at least 10 Hz (camera not bought) | step (h) |
| `/pose` | 50 Hz | `ros2 topic hz /pose` |
| `/odometry/filtered_own` | 50 Hz | |
| `/obstacle_list` | 10 Hz | |
| `/slip_ratio` | 10 Hz (ratio 0 while flow is off) | |
| `/cmd_vel` | 10 to 20 Hz when the planner drives | |
| `/estop` | event, and repeated every 0.5 s while the Mega reports a latch. `serial_bridge_node` publishes it from the E-stop byte of frame `0x01`. `ros2 topic echo /estop` and `/encoder_state --field estop` show the latch | |

Not healthy: `/encoder_state` silent (Mega not connected), `/scan` silent with code `80008004` in the log (LiDAR port), `/imu/data` silent (BNO085 wiring), `/pose` missing (no IMU yet).

## B.5 E-stop use

* Hardware button: press it to stop. The Mega zeroes the motor PWM at once and latches. It stays latched after you release the button.
* Pi side, latch by software: `ros2 topic pub -t 1 -w 1 /estop std_msgs/msg/Bool "{data: true}"`.
* **Clear a software latch.** Publish `true`, then `false`. A single `false` does NOT clear a software latch that the bridge has not seen: it sends a clear frame only on a true to false edge. (When the Mega already reports a latch, a single `false` makes the bridge send the clear frame; the Mega applies it only when pin 30 reads healthy.)

```bash
ros2 topic pub -t 1 -w 1 /estop std_msgs/msg/Bool "{data: true}"
ros2 topic pub -t 1 -w 1 /estop std_msgs/msg/Bool "{data: false}"
```

(`-w 1` waits for one subscriber, so the message is not lost before discovery.)
* **The hardware button reaches the stack through `/estop`** (bring-up guide section 5.4). `serial_bridge_node` publishes `/estop` True when the Mega reports a latch. `local_planner_node` then publishes a zero `/cmd_vel` and plans nothing. `task_state_machine_node` pauses the mission and moves its timers forward by the pause length. `/estop` is latched when EITHER the Mega or a software publisher latches. A software `false` does not lift a hardware latch. This is tested with a pseudo-terminal that plays the Mega (`tests/test_estop_hardware.py`). It never ran on a wired board.
* **Clear after a button press.** Release the button, then publish `/estop` `false`. The bridge sends the clear frame, the Mega clears only when pin 30 reads healthy, and the bridge publishes `false` when the Mega reports clear.
* **Resume order, always:**
  1. Decide: resume or stop. After a clear the Mega drives on the very next `/cmd_vel` frame, and the planner plans again from the current pose at the same moment (the mission continues). To NOT resume, stop the planner first: `Ctrl+C` the launch terminal. Never release a latched E-stop while the planner runs unless you want the mission to continue, with a person at the button.
  2. Release the button.
  3. Publish `/estop` `false` (or `true`, then `false`, for a software latch).
  4. Check `ros2 topic echo /estop --once` shows `false` and `ros2 topic echo /encoder_state --field estop --once` shows `0`.
  5. Check that the wheels do not move before the first waypoint is expected.
  Whether a relaunch resets the Mega through the serial port is **ASSUMED**, not tested: always check the `estop` field.
* The Mega stops the motors by itself 500 ms after the last `/cmd_vel` (not verified on a board).

## B.6 Shutdown order (ASSUMED order, derived)

Normal stop at the end of a run:
1. Stop the planner first: `Ctrl+C` in the launch terminal. Wait for the prompt. The motors stop within 0.5 s (watchdog).
2. Press the hardware E-stop.
3. Check that the wheels are still. Only now is it safe to touch the rover.
4. Shut down the Pi: `sudo shutdown now` (**ASSUMED** good practice: the card should not lose power during writes). Wait until the activity LED stops.
5. Open the master switch. Remove the main fuse if the rover is left alone.
6. Disconnect the battery for transport or storage.

Emergency: press the E-stop first, then do the steps above.

Release a latched E-stop only with the planner stopped, unless you want the mission to resume (B.5).

## B.7 Battery charging and storage (documented parts only)

* Charger: 14.6 V CC/CV, 5 A for the 12 Ah pack (`docs/BOM_FINAL.md` section 5: 0.4 C, about 2.6 h).
* The 5 A CC/CV charging module in the inventory: set CV to 14.4 to 14.6 V (4S LiFePO4). NOT 16.8 V, which is the 4S Li-ion value (`docs/INVENTORY_FINAL.md`). The module needs an input supply above the CV voltage.
* Cutoff 10 V, full 14.6 V, nominal 12.8 V. The BMS is rated 40 A continuous.
* Charge and store in a fire bag (bring-up guide section 12.1).
* Storage voltage, storage temperature and charge-current limits for the pack: NOT documented. Read the pack datasheet. Do not guess.

## B.8 After the run

Record results in the Record table at the end of `docs/REAL_ROVER_TUNING_GUIDE.md`. Note the ASSUMED values that you replaced by measurements.

## Not confirmed

* Everything in part B on the rover. The Pi boot time, the power-on and shutdown order, the relaunch behaviour of the Mega after an E-stop, and all rates (taken from `CLAUDE.md`, not measured).
