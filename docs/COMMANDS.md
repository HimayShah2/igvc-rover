# Common commands (cheat sheet)

Every command runs from the repo root: `cd ~/igvc-rover-master`.
Target: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic.

---

## 1. Every new terminal

```bash
cd ~/igvc-rover-master
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

`install/setup.bash` exists only after the first build (section 2).

---

## 2. Build

```bash
colcon build --symlink-install
```

Build one package and the workspace packages it depends on (faster). Use `--packages-up-to`: `--packages-select` alone does NOT build the dependencies (for example `igvc_msgs` after a `.msg` change):

```bash
colcon build --symlink-install --packages-up-to igvc_planning
```

Build in a shell that has only `/opt/ros/jazzy/setup.bash` sourced, not an old `install/setup.bash`. Then open a NEW shell, source `install/setup.bash`, and check that the new install is the one in use:

```bash
ros2 pkg prefix igvc_planning
ros2 pkg executables igvc_planning
```

Packages: `igvc_msgs`, `igvc_description`, `igvc_localization`, `igvc_perception`, `igvc_planning`, `igvc_control`, `igvc_simulation`, `igvc_bringup`, `bno08x_ros2_driver`, `sllidar_ros2`.

With `--symlink-install`, Python edits take effect without a rebuild. Rebuild after you:
- add a new file or node,
- change `setup.py` or `package.xml`,
- change `.msg` files (in `igvc_msgs`),
- change launch, URDF or world files that are installed.

If you are not sure, rebuild. Then source `install/setup.bash` again.

Clean build (when the build acts strangely):

```bash
rm -rf build install log && colcon build --symlink-install
```

---

## 3. Checks before every commit (both must pass)

```bash
python3 tools/validation/validate_workspace.py
```

```bash
python3 -m pytest -q tests
```

A test run counts only if tests really ran. Read the pytest summary: it must say `N passed` with N above 0 (a run that collects nothing is not a pass). If you use `colcon test` (package tests, not the `tests/` folder), use a fresh result directory and the checker of the `ros2-development` skill (exit 0 = executed and passing, 1 = a recorded failure, 2 = empty, all skipped or unreadable):

```bash
results="$(mktemp -d /tmp/ros2-test-results.XXXXXX)"
colcon test --packages-select igvc_planning --return-code-on-test-failure --python-testing pytest --test-result-base "$results" &&
python3 .agents/skills/ros2-development/scripts/check_test_results.py "$results" --packages igvc_planning
```

One test file, or tests whose names match a word:

```bash
python3 -m pytest -q tests/test_pick_all.py
```

```bash
python3 -m pytest -q tests -k flow
```

Firmware rules check too:

```bash
python3 tools/validation/validate_workspace.py --strict-firmware
```

To run the workspace check on every `git commit` automatically, install the hook (once):

```bash
cp tools/validation/pre-commit .git/hooks/pre-commit && chmod +x .git/hooks/pre-commit
```

---

## 4. Simulation by hand

Gazebo with a window and the full autonomy stack:

```bash
ros2 launch igvc_simulation simulation.launch.py
```

Launch arguments (`name:=value`):

| Argument | Default | Meaning |
| :--- | :--- | :--- |
| `gui` | `true` | `false` = headless Gazebo (no window) |
| `start_stack` | `true` | `false` = only Gazebo + bridges, no autonomy nodes |
| `world_file` | `igvc_arena.sdf` | full path to another world SDF |
| `rviz` | `false` | `true` = also open RViz |
| `sim_flow` | `true` | simulated optical-flow sensor publishes `/vo_speed` (the pose speed source: there are no wheel encoders). `false` turns it off (also `IGVC_SIM_FLOW=0`) |
| `arm_enabled` | `false` | `true` = start the arm nodes and the payload stage. The PoC runs without the arm. `false` also removes the arm from the simulated model (xacro argument `with_arm`) |
| `movers_enabled` | `false` | `true` = the planner, state machine and `dynamic_obstacle_node` treat moving obstacles as movers (bands, wait and dash). Off for the PoC |
| `down_camera` | `true` | the model gets the downward front camera (`/camera_down/image_raw`); `lane_estimator_node` reads it and `camera_node` runs with `lane_enabled:=false`. `false` = the top camera does the lane (then set `camera_pitch` 0.08 in `robot_geometry.yaml`) |
| `use_camera_speed` | `false` | `true` = also run `visual_odometry_node` (a second `/vo_speed` publisher: do not combine with the sim flow sensor) |
| `compress_camera` | `false` | `true` = start the `image_transport` republisher that makes `/camera/image_annotated/compressed` (JPEG; needs `ros-jazzy-image-transport` and `ros-jazzy-compressed-image-transport`) |
| `camera_jpeg_quality` | `80` | JPEG quality 1..100 of that topic |

Examples:

```bash
ros2 launch igvc_simulation simulation.launch.py gui:=false
```

```bash
ros2 launch igvc_simulation simulation.launch.py rviz:=true sim_flow:=false
```

Demo with the RViz cockpit (see `docs/VISUAL_SIMULATION_GUIDE.md`):

```bash
ros2 launch igvc_simulation visual_simulation.launch.py
```

The stack (`start_stack:=true`, default) already starts `task_state_machine_node`, so the full mission runs. With `start_stack:=false` only Gazebo and the bridges run. To start the mission node alone on top of that:

```bash
ros2 run igvc_planning task_state_machine_node --ros-args -p use_sim_time:=true
```

Stop: `Ctrl+C` in the launch terminal. Then check that nothing is left (section 9).

---

## 5. Real rover (Raspberry Pi 5)

```bash
ros2 launch igvc_bringup rover_bringup.launch.py
```

| Argument | Default | Meaning |
| :--- | :--- | :--- |
| `params_file` | `igvc_bringup/config/rover_params.yaml` | all node parameters |
| `arm_enabled` | `false` | `true` = the manipulator is fitted (arm nodes, payload stage). The PoC runs without it |
| `movers_enabled` | `false` | `true` = moving-obstacle logic on (planner, state machine, `dynamic_obstacle_node`) |
| `down_camera` | `false` | `true` = a second USB webcam looks down (`/camera_down/image_raw`, `v4l2_camera`); it does the lane, the top camera does not. Not fitted yet |
| `down_camera_device` | `/dev/video_down` | video device of that webcam |
| `checkpoint_file` | `igvc_bringup/config/checkpoint_map.yaml` | unused: QR codes only select the route, they never correct the pose. The file holds `checkpoints: {}` |
| `imu_source` | `serial` | where `/imu/data` comes from: `serial` (Mega), `bno08x_driver` or `i2c` |
| `speed_source` | `flow` | `flow` or `fused`. There is no `encoders` mode: the rover has no wheel encoders and the node raises an error for it |
| `use_battery_voltage` | `false` | use `/battery_voltage` in the motor model |
| `use_camera_speed` | `false` | run `visual_odometry_node` (camera ground speed on `/vo_speed`) |
| `use_sim_time` | `false` | listed by `--show-args` (declared in the included `sensors.launch.py`) |
| `enable_lidar` | `true` | start `sllidar_node` (also from `sensors.launch.py`) |
| `enable_camera_driver` | `false` | start `camera_ros` (CSI camera; not a USB webcam driver) |
| `top_camera_usb` | `false` | `true` = the top camera is a USB webcam: starts `v4l2_camera` on `/camera/image_raw` (needs `ros-jazzy-v4l2-camera`; not run on hardware). Use with `enable_camera_driver:=false` |
| `top_camera_device` | `/dev/video_top` | video device of the top webcam (udev alias not in `tools/99-igvc-rover.rules` yet) |
| `compress_camera` | `true` | JPEG republisher for `/camera/image_annotated/compressed` (on by default on the rover; `false` in `simulation.launch.py`) |
| `camera_jpeg_quality` | `80` | JPEG quality |

The rows `use_sim_time` to `camera_jpeg_quality` come from the included `sensors.launch.py`; `--show-args` lists them. Passing them to `rover_bringup.launch.py` was not run here. Node parameters (`scan_match_enabled`, `enable_flow_vo`, `route_file`, `require_route`) are NOT launch arguments: put them in a copy of `rover_params.yaml` and pass `params_file:=<copy>`.
Sensors only, or teleop with a joystick:

```bash
ros2 launch igvc_bringup sensors.launch.py
```

```bash
ros2 launch igvc_bringup teleop.launch.py joy_dev_id:=0
```

Parameters: edit a copy of `src/igvc_bringup/config/rover_params.yaml` and pass `params_file:=<copy>`, or use the tuning GUI (`tools/tuning/igvc_tuner`, [docs/bringup/TUNING_GUI.md](bringup/TUNING_GUI.md): 324 parameters with help, geometry and mounts, live views, calibration scripts, start / stop, E-stop). Values set live are not kept; "Export to config" in the GUI writes them to the YAML. Not run on the real rover.

---

## 6. Look at a running system

```bash
ros2 node list
```

```bash
ros2 topic list -t
```

```bash
ros2 topic hz /scan
```

```bash
ros2 topic echo /pose --once
```

```bash
ros2 topic info /cmd_vel --verbose
```

```bash
ros2 param list /local_planner_node
```

```bash
ros2 param get /local_planner_node max_v
```

```bash
ros2 param set /local_planner_node max_v 0.4
```

```bash
ros2 interface show igvc_msgs/msg/ArmCommand
```

```bash
ros2 run tf2_tools view_frames
```

The topic list with types and rates is in `CLAUDE.md` section 3. Parameter names change: check them with `ros2 param list` before `param set`.

### Drive the rover by hand (sim or real)

```bash
ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}, angular: {z: 0.0}}"
```

The firmware stops the motors 500 ms after the last `/cmd_vel`, so use `--rate`, not `--once`.

E-stop latch and clear. The bridge needs a true to false edge: a single `false` does NOT clear the latch. Publish `true`, then `false` (`-t 1 -w 1` waits for a subscriber):

```bash
ros2 topic pub -t 1 -w 1 /estop std_msgs/msg/Bool "{data: true}"
```

```bash
ros2 topic pub -t 1 -w 1 /estop std_msgs/msg/Bool "{data: false}"
```

Send a goal to the planner without the state machine:

```bash
ros2 topic pub --once /target_waypoint geometry_msgs/msg/PoseStamped "{header: {frame_id: odom}, pose: {position: {x: 5.0, y: 0.0}}}"
```

### Run one node alone

```bash
ros2 run igvc_perception camera_node --ros-args -p use_sim_time:=true
```

Nodes per package:
- `igvc_perception`: `camera_node`, `lane_estimator_node`, `lidar_obstacle_node`, `dynamic_obstacle_node`, `visual_odometry_node`
- `igvc_planning`: `local_planner_node`, `task_state_machine_node` (library modules: `qr_route.py`, `crossing_wait.py`, `grasp_plan.py`, `mover_model.py`)
- `igvc_localization`: `pose_estimator_node`, `checkpoint_correction_node` (LiDAR landmark fix), `slip_detector_node`, `occupancy_grid_mapping_node`, `bno085_i2c_node`
- `igvc_control`: `serial_bridge_node`, `arm_ik_solver_node`, `arm_manipulator_node`
- `igvc_simulation`: `simulated_mega_bridge`, `sim_flow_sensor_node`, `visual_telemetry_node`, `live_vision_dashboard`

---

### Runtime checks (frames, QoS, IMU, odometry direction)

Real scripts from the `ros2-troubleshooting` skill, in `.agents/skills/ros2-troubleshooting/scripts/`. Source the workspace first. Exit codes for all four: 0 = PASS, 1 = FAIL, 2 = inconclusive (no data, no ROS, bad request). A PASS covers only the property checked, not the whole system.

| Check | Command | Notes for this rover |
| :--- | :--- | :--- |
| QoS compatibility of one topic | `python3 .agents/skills/ros2-troubleshooting/scripts/check_qos_compat.py --topic /scan` | `ros2 topic echo` negotiates its own QoS, so it cannot answer this. A topic can pass and still not deliver latched history |
| TF tree and sensor mounts | `python3 .agents/skills/ros2-troubleshooting/scripts/check_tf_tree.py --no-global --base base_link --sensors lidar_link,imu_link,camera_link` | `pose_estimator_node` publishes `odom` -> `base_link`; there is NO `map` frame, so use `--no-global`. Compare the printed roll/pitch/yaw with how each sensor is really mounted. Frame ids have no leading slash |
| IMU gravity on base +Z | `python3 .agents/skills/ros2-troubleshooting/scripts/check_imu_gravity.py --topic /imu/data` | Rover flat and still. Needs TF `base_link` -> `imu_link` (the bridge stamps `imu_link`). The Mega firmware default sends the standard rotation vector; check that the accel includes gravity |
| Odometry direction | `python3 .agents/skills/ros2-troubleshooting/scripts/check_odom_direction.py --topic /odometry/filtered_own --dist 1.0` | Push the rover forward by hand about 1 m when asked. Checks direction only, NOT distance scale or track width |

Frame rules (REP 103 / REP 105): `+x` forward, `+y` left, `+z` up, `+yaw` counter-clockwise (turning left). `/cmd_vel` `linear.x > 0` must move the rover forward. `base_link` is the point on the ground between the wheels (the wheel joints sit `wheel_radius` above it in `rover.urdf.xacro`). Fix an inverted motor in the firmware or the wiring, not in application code.

---

## 7. Automatic stage tests (headless Gazebo, judged on ground truth)

All scripts are in `tools/validation/robust/`. Each one starts and stops its own Gazebo.
- Only ONE Gazebo at a time. If a manual simulation is running, stop it first.
- Gazebo lock file: `poc_bench.py` and `s9_batch.py` take `flock` on `/tmp/claude-1000/gz.lock` themselves (`claude-1000` is the user id of the dev PC). To serialise other scripts by hand, wrap them in `flock <any lock file>`, for example `flock /tmp/gz.lock python3 tools/validation/robust/s1_navigation.py`. All callers must use the SAME file.
- Most scripts take case-name words as arguments. No argument = all cases. A word selects every case whose name contains it.

| Test | Command | What it checks |
| :--- | :--- | :--- |
| Navigation | `python3 tools/validation/robust/s1_navigation.py` | 12 cases: straight, turns, cones, bridge, ramp, tunnel, rough/slick, parking |
| One navigation case | `python3 tools/validation/robust/s1_navigation.py "narrow bridge"` | |
| Lane following | `python3 tools/validation/robust/s1c_lane_course.py` | env `S1C_COURSE=mixed\|sbend\|uturn` |
| Camera signs/QR/lamp | `python3 tools/validation/robust/s2_camera.py` | arrows, speed 30/50, STOP, QR, traffic light |
| Sign actions | `python3 tools/validation/robust/s2b_sign_actions.py` | rover reacts to the signs |
| Moving obstacle | `python3 tools/validation/robust/s3_dynamic.py` | yield / avoid / stress cases |
| Vision grasp | `python3 tools/validation/robust/s4b_vision_grasp.py` | pick from the pedestal, place on the deck |
| Single-object picks only | `python3 tools/validation/robust/s4b_vision_grasp.py "straight on" "0.25 m left" "0.25 m right" "starts close" "from the east, heading"` | |
| Multi-object picks | `python3 tools/validation/robust/s4b_vision_grasp.py objects` | 2 and 3 objects |
| Grasp while driving | `python3 tools/validation/robust/s12_grasp_driving.py` | trigger stop from speed, then pick |
| E-stop / watchdog | `python3 tools/validation/robust/s6_estop_watchdog.py` | 500 ms watchdog, E-stop latch |
| Boundary | `python3 tools/validation/robust/s7_boundary.py` | stays inside the (assumed) fence |
| Endurance | `python3 tools/validation/robust/s8_endurance.py` | 3 min loop |
| Localization drift | `python3 tools/validation/robust/loc_drift.py` | pose error vs ground truth |
| PoC benchmark maps (the PoC acceptance) | `python3 tools/validation/robust/poc_bench.py 1 --headless` (`all` = 6 maps) | full mission on a benchmark map, judged on ground truth; takes the Gazebo lock itself |
| Other suites | `s1b_lane.py`, `s1c_lane_course.py`, `s2c_decision_zone.py`, `s4_grasp.py`, `s5_parking.py`, `s10_ramp_sweep.py`, `s11_lane_return.py`, `s13_lidar_fix.py`, `s14_curve_dynamic.py`, `odo_fused.py`, `vo_probe.py`, `flow_calib.py` | see the docstring at the top of each file (`tools/validation/robust/README.md`). Do not rely on `--help`: `s9_envs.py` treats it as an env name and tries to run every env |
| E-stop / IMU data path | `python3 tools/validation/robust/data_path.py` | rates, no-encoder ticks = 0, signs |
| URDF static check | `python3 tools/validation/robust/s0_conformance.py --static-only` | no Gazebo |

Results: JSON in `tools/validation/robust/results/` (change with `ROBUST_RESULTS=<dir>`).
Node logs: set `S1_LOGS=<dir>`, `S3_LOGS=<dir>`, `S4B_LOGS=<dir>`, `S12_LOGS=<dir>` and so on before the command, for example:

```bash
S4B_LOGS=/tmp/s4b_logs python3 tools/validation/robust/s4b_vision_grasp.py "straight on"
```

Useful environment variables (all tests):

| Variable | Meaning |
| :--- | :--- |
| `IGVC_TEST_SPEED_SOURCE=flow` | test with `speed_source` flow (also turns on the sim flow sensor) |
| `IGVC_SIM_GUI=1` | show the Gazebo window during the test |
| `IGVC_TEST_DOMAIN` / `IGVC_GZ_PARTITION` | other ROS domain / Gazebo partition (default 43 / `robust_tests`) |
| `IGVC_SIM_REALISTIC_NOISE=1` | add sensor noise in the sim |

Example: the navigation test in flow mode with the window open:

```bash
IGVC_SIM_GUI=1 IGVC_TEST_SPEED_SOURCE=flow python3 tools/validation/robust/s1_navigation.py
```

---

## 8. Full mission (S9) and the 48 environments

One full mission on the default arena:

```bash
python3 tools/validation/robust/s9_mission.py
```

Env variants (`e00`..`e29` core, `e30`..`e32` shape, `e33`..`e35` multi-pick, `e36`..`e47` path envs with extra obstacles inside a lane). Check that all variant worlds build, without Gazebo:

```bash
python3 tools/validation/robust/s9_envs.py --check
```

Run some envs headless, results in `--out`:

```bash
python3 tools/validation/robust/s9_envs.py --out /tmp/s9_envs e00 e05
```

Watch one env in the Gazebo window:

```bash
python3 tools/validation/robust/s9_envs.py --gui e12
```

By tag: `--tag core`, `--tag shape`, `--tag multipick`, `--tag path`, `--tag all`.

Unattended batch with screenshots, a video per env and the failure report:

```bash
python3 tools/validation/robust/s9_batch.py e00 e01 e02 --out /tmp/s9_batch
```

Failure report again for a finished batch (writes `eNN/FAILURE.md`, `path.png`, `timeseries.png` and `failures_index.md`):

```bash
python3 tools/validation/robust/s9_failure_report.py /tmp/s9_batch
```

S9 variables: `S9_LOGS=<dir>`, `S9_WORLD=<sdf>`, `S9_TIMEOUT_S`, `S9_CONTACT_CLR` (default 0.02 m), `S9_LAMP_OFFSET`, `S9_LANE_ESTIMATOR=0` (skips `lane_estimator_node`, which runs by default).

A full S9 run takes several minutes per env. While you fix code, use the short stage tests in section 7 first.

---

## 9. Leftover processes

See what is still running:

```bash
ps -eo pid,pgid,etimes,args | grep -E "gz sim|ros2 launch|igvc_|_node" | grep -v grep
```

Stop one process (use the PID from the list):

```bash
kill -INT <PID>
```

If it does not stop after 10 s:

```bash
kill -TERM <PID>
```

Do not use `pkill` or `killall`: they can kill processes that you need on the real rover.
Two simulations on the same ROS domain mix their data, so stop the old one first.

---

## 10. Git

```bash
git status --short
```

```bash
git log --oneline -10
```

```bash
git diff
```

Commit (after section 3 passes) and push:

```bash
git add <files> && git commit -m "fix(planner): short description"
```

```bash
git push origin master
```

Never commit `_tmp_*.png`, `_variant_*.sdf`, `.claude/worktrees/` or `.claude/parked/`.

---

## 11. Where to edit what

| To change | File |
| :--- | :--- |
| Node parameters (speeds, gains, thresholds) | `src/igvc_bringup/config/rover_params.yaml` |
| QR checkpoint positions (unused: QR codes only select the route; the file is empty) | `src/igvc_bringup/config/checkpoint_map.yaml` |
| Planner logic | `src/igvc_planning/igvc_planning/local_planner_node.py` |
| Mission stages, pick sequence | `src/igvc_planning/igvc_planning/task_state_machine_node.py`, `grasp_plan.py` |
| Camera: signs, lamp, QR, payload | `src/igvc_perception/igvc_perception/camera_node.py`, `payload_shape.py` |
| Lane detection | `src/igvc_perception/igvc_perception/lane_estimator_node.py` |
| Pose and speed fusion | `src/igvc_localization/igvc_localization/pose_estimator_node.py`, `flow_imu_fusion.py` |
| Serial link to the Mega | `src/igvc_control/igvc_control/serial_bridge_node.py` (protocol: `CLAUDE.md` section 5) |
| Rover model, sensor mounts | `src/igvc_description/urdf/rover.urdf.xacro` |
| Arena world | `src/igvc_simulation/worlds/igvc_arena.sdf` |
| Simulated Mega (sim only) | `src/igvc_simulation/igvc_simulation/simulated_mega_bridge.py` |

Typical loop after a manual edit:
1. Edit the file.
2. Run `colcon build --symlink-install` if the change needs it (section 2), then `source install/setup.bash`.
3. Run `python3 -m pytest -q tests`.
4. Run the one stage test that covers your change (section 7).
5. Run section 3, then commit and push.
