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

Build only one package (faster):

```bash
colcon build --symlink-install --packages-select igvc_planning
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
| `sim_flow` | `false` | `true` = simulated optical-flow sensor publishes `/vo_speed` |

Examples:

```bash
ros2 launch igvc_simulation simulation.launch.py gui:=false
```

```bash
ros2 launch igvc_simulation simulation.launch.py rviz:=true sim_flow:=true
```

Demo with the RViz cockpit (see `docs/VISUAL_SIMULATION_GUIDE.md`):

```bash
ros2 launch igvc_simulation visual_simulation.launch.py
```

The full mission state machine is not part of the stack. To run it on top of a running simulation:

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
| `checkpoint_file` | `igvc_bringup/config/checkpoint_map.yaml` | QR checkpoint positions |
| `imu_source` | `serial` | where `/imu/data` comes from: `serial` (Mega), `bno08x_driver` or `i2c` |
| `speed_source` | `encoders` | `encoders`, `fused` or `flow` |
| `use_battery_voltage` | `false` | use `/battery_voltage` in the motor model |
| `use_camera_speed` | `false` | use camera visual odometry for `/vo_speed` |

Sensors only, or teleop with a joystick:

```bash
ros2 launch igvc_bringup sensors.launch.py
```

```bash
ros2 launch igvc_bringup teleop.launch.py joy_dev_id:=0
```

Parameters to tune live: edit `src/igvc_bringup/config/rover_params.yaml` (the simulation uses the same file).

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

E-stop latch and clear:

```bash
ros2 topic pub --once /estop std_msgs/msg/Bool "{data: true}"
```

```bash
ros2 topic pub --once /estop std_msgs/msg/Bool "{data: false}"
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
- `igvc_planning`: `local_planner_node`, `task_state_machine_node`
- `igvc_localization`: `pose_estimator_node`, `checkpoint_correction_node`, `slip_detector_node`, `occupancy_grid_mapping_node`, `bno085_i2c_node`
- `igvc_control`: `serial_bridge_node`, `arm_ik_solver_node`, `arm_manipulator_node`
- `igvc_simulation`: `simulated_esp32_bridge`, `sim_flow_sensor_node`, `visual_telemetry_node`, `live_vision_dashboard`

---

## 7. Automatic stage tests (headless Gazebo, judged on ground truth)

All scripts are in `tools/validation/robust/`. Each one starts and stops its own Gazebo.
- Only ONE Gazebo at a time. If a manual simulation is running, stop it first.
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
| Encoder/IMU contract | `python3 tools/validation/robust/data_path.py` | rates, CPR, signs |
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

## 8. Full mission (S9) and the 36 environments

One full mission on the default arena:

```bash
python3 tools/validation/robust/s9_mission.py
```

Env variants (`e00`..`e29` core, `e30`..`e32` shape, `e33`..`e35` multi-pick). Check that all variant worlds build, without Gazebo:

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

By tag: `--tag core`, `--tag shape`, `--tag multipick`, `--tag all`.

Unattended batch with screenshots, a video per env and the failure report:

```bash
python3 tools/validation/robust/s9_batch.py e00 e01 e02 --out /tmp/s9_batch
```

Failure report again for a finished batch (writes `eNN/FAILURE.md`, `path.png`, `timeseries.png` and `failures_index.md`):

```bash
python3 tools/validation/robust/s9_failure_report.py /tmp/s9_batch
```

S9 variables: `S9_LOGS=<dir>`, `S9_WORLD=<sdf>`, `S9_TIMEOUT_S`, `S9_CONTACT_CLR` (default 0.02 m), `S9_LAMP_OFFSET`, `S9_LANE_ESTIMATOR=1`.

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
| QR checkpoint positions | `src/igvc_bringup/config/checkpoint_map.yaml` |
| Planner logic | `src/igvc_planning/igvc_planning/local_planner_node.py` |
| Mission stages, pick sequence | `src/igvc_planning/igvc_planning/task_state_machine_node.py`, `grasp_plan.py` |
| Camera: signs, lamp, QR, payload | `src/igvc_perception/igvc_perception/camera_node.py`, `payload_shape.py` |
| Lane detection | `src/igvc_perception/igvc_perception/lane_estimator_node.py` |
| Pose and speed fusion | `src/igvc_localization/igvc_localization/pose_estimator_node.py`, `flow_imu_fusion.py` |
| Serial link to the Mega | `src/igvc_control/igvc_control/serial_bridge_node.py` (protocol: `CLAUDE.md` section 5) |
| Rover model, sensor mounts | `src/igvc_description/urdf/rover.urdf.xacro` |
| Arena world | `src/igvc_simulation/worlds/igvc_arena.sdf` |
| Simulated Mega (sim only) | `src/igvc_simulation/igvc_simulation/simulated_esp32_bridge.py` |

Typical loop after a manual edit:
1. Edit the file.
2. Run `colcon build --symlink-install` if the change needs it (section 2), then `source install/setup.bash`.
3. Run `python3 -m pytest -q tests`.
4. Run the one stage test that covers your change (section 7).
5. Run section 3, then commit and push.
