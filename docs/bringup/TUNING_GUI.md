# Tuning GUI (`tools/tuning/igvc_tuner`)

A desktop program for the whole team. It reads and sets the parameters of the running nodes, shows the key topics, walks through
[REAL_ROVER_TUNING_GUIDE.md](../REAL_ROVER_TUNING_GUIDE.md), edits the rover geometry and sensor mounts, and keeps profiles.
Nobody has to edit YAML by hand or remember a parameter name.

**Status.** Tested on a PC against the simulator (headless Gazebo, `simulation.launch.py` started from the GUI) and against test nodes. **Not tested:** the real rover, a
network between a laptop and the Pi, a real `ssh -X` session (this PC has no sshd: `ssh -o BatchMode=yes localhost true` gives `Connection refused`; the X display
path was tested with a second X server, Xephyr), the real camera, the Mega serial port.
Screenshots: `tuner_*.png` come from stand-in nodes and a small synthetic publisher for `/imu/data`, `/scan`, `/vo_speed` and `/battery_voltage` (parameter tabs, no
live views); `sim_*.png` and `run_*.png` show real data of the simulator (LiDAR, map, plots, topics, camera, calibration, start / stop).

## 1. Install

```bash
sudo apt install python3-pyqt5 python3-yaml
```

Optional, for the compressed camera topic (installed on the Pi, the laptop needs nothing for it): `sudo apt install ros-jazzy-image-transport ros-jazzy-compressed-image-transport`
(or the set `ros-jazzy-image-transport-plugins`). pyqtgraph is not used (QPainter only).

ROS 2 Jazzy and the built workspace are needed (`colcon build --symlink-install`). The wrapper `tools/tuning/igvc_tuner` sources
`/opt/ros/jazzy/setup.bash` and `install/setup.bash` for you.

## 2. Start it

| Where | Command |
|---|---|
| Team laptop, same network as the rover | `ROS_DOMAIN_ID=10 tools/tuning/igvc_tuner` |
| On the Raspberry Pi over SSH | `ssh -X pi@<ip>`, then `ROS_DOMAIN_ID=10 tools/tuning/igvc_tuner` |
| Dev PC with the simulator | `tools/tuning/igvc_tuner` with the domain id of the simulator run (not 43: the automatic tests use it) |
| From the old menu | `python3 tools/tuning/tuner_menu.py`, choice 1 |

`ROS_DOMAIN_ID=10` is the value in the bringup guides (**ASSUMED**). It must be the same on the laptop and on the Pi.
A desktop entry example is in `tools/tuning/igvc_tuner.desktop.example`.

## 3. The window

The bar on top is always visible: the domain id, one red or green chip per expected node (serial_bridge, pose_estimator, local_planner,
task_state_machine, lane_estimator, lidar_obstacle, dynamic_obstacle, camera, checkpoint_correction, slip_detector), the big
**E-STOP** button and **Clear E-stop**.

* **E-STOP** publishes `true` on `/estop` (5 times). It warns when nothing listens on `/estop`. Always keep the hardware E-stop within reach.
* **Clear E-stop** asks first, then publishes `true` and, 1 s later, `false`. A single `false` does not clear the latch (BRINGUP_GUIDE 5.2).
* The GUI never publishes `/cmd_vel`. The only topic it publishes is `/estop`.

### Connection
![Connection](img/tuner_00_connection.png)

Domain id, RMW, a list of all live nodes (refresh), and which of them the stack expects. Empty list: see section 5.

### Parameter tabs
Every row: the name, the live value (read with the node's `get_parameters` service), an editor (spin box with limits, check box, list box
or text), the unit, **Set**, **Default**, a marker, the result of the last set, and one line of text.

* **Set** sends the value (`set_parameters`) and reads it back. The result line says `set, read back ...` or `failed: <reason>`.
* A yellow editor = a value that was not sent yet. Enter in the field also sends it. The mouse wheel does not change a value unless the field has focus.
* **Default** puts the YAML value (`rover_params.yaml`) in the editor, or the code default when the YAML has none. It does not send it.
* The marker says `= YAML file`, `= code default` or `differs from ... (value)`.
* <span style="color:#ef8f00">restart needed</span>: the node reads the value once, at start. A live set is stored in the node but not used until the node restarts. All other rows act at once.
  This list was made from the code (`tests/test_tuner_profiles.py` checks it against the node sources).

| Tab | Parameters | Of these, restart needed |
|---|---|---|
| Drive / motor model | 17 | 16 |
| Localization | 33 | 29 |
| Planner | 91 | 16 |
| Lane | 53 | 26 |
| Obstacles / movers | 41 | 13 |
| Signs & state machine | 77 | 28 |
| Serial bridge | 12 | 12 |

Total 324 parameters, 140 need a restart (counted from `tuner_catalog.py` on 2026-12-08). Not in the catalogue on purpose: array and file-path parameters (`narrow_zones`, `boundary_polygon`, `traversable_zones`, `tape_view_x`, `route_file` ...), arm / payload grasp parameters (the PoC has no arm), topic names, frame names and geometry copies read from `robot_geometry.yaml` (use the Geometry tab). `tests/test_tuner_profiles.py` checks name, default and restart flag of every catalogue row against the node sources. Most planner limits (`max_v`, `max_w`, `safety_margin`, `goal_tolerance`,
`horizon_s`, `max_decel`), the whole motor model (`motor_gain`, `motor_tau`, `motor_turn_k`, `nominal_voltage`, `icr_x`, flow settings),
the lane camera values and everything of the serial bridge are read only at start.

| | |
|---|---|
| ![Drive](img/tuner_01_drive.png) | ![Localization](img/tuner_02_localization.png) |
| ![Planner](img/tuner_03_planner.png) | ![Lane](img/tuner_04_lane.png) |
| ![Obstacles](img/tuner_05_obstacles.png) | ![Signs](img/tuner_06_signs.png) |
| ![Serial](img/tuner_07_serial.png) | |

Images in order: Drive / motor model, Localization, Planner, Lane, Obstacles / movers, Signs & state machine, Serial bridge.
The red `camera_node` / `serial_bridge_node` rows of an offline node show `node offline`.

### Geometry & mounts
![Geometry](img/tuner_08_geometry.png)

Every size and mount point of the rover is in one file: `src/igvc_description/config/robot_geometry.yaml`. The URDF reads it, and the nodes use it as
the default of their parameters. Edit the numbers here to match the real rover. Axes follow REP 103: x forward, y left, z up; roll about x (+ = right side down),
pitch about y (+ = nose down), yaw about z (+ = turn left). The top view and the side view are redrawn at every change.

* **Apply to running nodes** sets the parameters of the live nodes that use a changed value. The text in orange says which ones need a restart.
* **Save to YAML ...** shows a diff and asks. Only the numbers of the changed keys are replaced; comments stay. The old file is copied to `robot_geometry.yaml.bak`
  (and a dated copy in `tools/tuning/profiles/backups/`). Nothing is written without your OK.
* **Regenerate Mega header** (after `wheel_radius` or `track_width`) runs `tools/geometry/gen_firmware_geometry.py` in a terminal. Then flash the Mega.
* **TF check** runs `check_tf_tree.py` of the `ros2-troubleshooting` skill in a terminal (needs `robot_state_publisher`; restart it after a save).
* y, roll, pitch and yaw of the LiDAR, IMU and camera are in the URDF only. The nodes still assume 0 for them, and the tab says so.
* Group **Ultrasonic mounts** (12 keys): height, the corner insets, the 5 sensor directions (yaw), field of view and range limits of the 5 ultrasonic sensors. The planner (`local_planner_node`) places every echo point with them (`chassis_length` / `chassis_width` and the insets give the position). Limit of the model: 4 corner sensors with ONE inset pair, one height and one field of view, and the rear sensor on the centre line. A sensor at the front centre, on a side, or two corners with different insets cannot be expressed: pick the nearest corner values and accept the error, or extend the model (code change in `ultrasonic_avoidance.compute_sensor_poses` and the URDF). Measure with a tape from the chassis edge and a protractor for the yaw. The LiDAR tab draws the 5 cones and the range read on `/ultrasonic/<name>` (violet).
* The MTF-02P flow sensor has no entry in `robot_geometry.yaml`. Its position is the two parameters `flow_pos_x` and `flow_pos_y` of `serial_bridge_node` (Serial bridge tab, metres from `base_link`); the URDF has no flow link.
* `rover_params.yaml` has a stale `wheel_base: 0.720` (the real file value is `wheelbase: 0.754`). No node reads it.

### Help panel: what it does, how to find it, how to set it
![Help](img/tuner_03_planner.png)

Press the **?** button next to a parameter or geometry value. The panel on the right shows three parts: what it does (and what goes wrong when it is too high or too low),
how to find or calculate it (the measurement, the script, the guide step; "No documented method" with a keep-the-default rule when the repo has none),
and how to set it (live or restart, which node, the editor range, the step, and the order relative to other values). The one-line text stays as a tooltip.
The texts are in `tools/tuning/tuner_catalog.py` and `tools/tuning/tuner_geometry.py`. The full list for every value, generated from the same data, is
[TUNING_PARAMETERS.md](TUNING_PARAMETERS.md) (regenerate it with `python3 tools/tuning/gen_tuning_docs.py`; a test fails when it is out of date).
The editor range is a sane limit of the GUI, not a limit of the node.

### Live monitor
![Monitor](img/tuner_09_monitor.png)

Rate, latest value and age of `/imu/data`, `/scan`, `/vo_speed`, `/battery_voltage`, `/cmd_vel`, `/pose`, `/lane_offset_v2`, `/slip_ratio`,
`/speed_limit` and `/estop`. Green: rate at least 90 percent of the value in CLAUDE.md section 3. Amber: 50 to 90 percent. Red: slower, no data or no publisher.
`/vo_speed` is green when quality is 0.3 or more. `/estop` is red while the latch is on. The GUI subscribes best-effort (this fits best-effort and
reliable publishers); for a latched topic (`/speed_limit`) it uses reliable and transient-local so it also gets the latched value.

### View tabs (real data)
All views subscribe to existing topics only (CLAUDE.md section 3). The QoS follows the publishers (best-effort normally, reliable + latched for latched topics),
and `check_qos_compat.py` reports no mismatch for any of them (see Test results below). The camera is the only heavy one.

**LiDAR.** `/scan` in base_link (front = up) with range rings every metre, the sector the sensor really reports, the footprint and `lidar_x` from `robot_geometry.yaml`, the 5 ultrasonic sensors as violet cones (field of view, from the Ultrasonic mounts group of `robot_geometry.yaml`) with the range read on `/ultrasonic/<name>` as a filled cone (`inf` = no echo, `-` = no message in 2 s),
`/obstacle_list` (orange circles) and `/dynamic_obstacles` (red). The messages carry no velocity, so the arrow of a mover is estimated from two successive messages
(nearest neighbour, ego motion removed with `/pose`). Wheel = zoom, drag = pan.
![LiDAR](img/sim_10_lidar.png)

**Map.** `/map` (occupancy grid), the tape points of `/lane_tape_points` accumulated in the odom frame with the pose at their stamp, the `/pose` trail, every
`/target_waypoint` seen (the current one is dark pink), `/homing_path`, and `/checkpoint_correction` events (green). Follow-rover toggle, pan, zoom, "Show /map area".
The `/map` grid of `occupancy_grid_mapping_node` is a fixed 20 x 20 m window at `origin_x` / `origin_y` (default -10, -10): on a long course the rover leaves it.
In the simulator that node is not part of `simulation.launch.py`; for the screenshot it was started by hand with the sim clock.
![Map](img/sim_11_map.png)

**Velocity & localization.** Last 60 s: commanded `/cmd_vel` v and w against measured `/odometry/filtered_own`, `/vo_speed` x and quality, IMU yaw, `/pose` x and y, slip ratio,
battery; the current numbers on top. (In the `poc_bench` harness the slip detector is not started, so the slip plot was empty there; `simulation.launch.py` starts it.)
![Velocity](img/sim_12_velocity.png)

**Topics.** Every topic of the domain with type, publisher and subscriber count. "Measure rate and bandwidth" subscribes raw to every topic for 3 s (images only when ticked)
and shows Hz and bytes per second. Click a topic: its latest message as an expandable field tree (any type, also `igvc_msgs`; long arrays are cut), Pause button, filter box.
The tree is built from `get_fields_and_field_types()` of the generated class (`rosidl_runtime_py.utilities.get_message` finds the class from the type string).
![Topics](img/sim_13_topics.png)

**Camera.** The GUI uses the lightest topic that has a publisher: `/camera/image_annotated/compressed` (JPEG), then `/camera/image_annotated`, then `/camera/image_raw`, and shows
at most 5 frames per second with the resolution, rate and bandwidth. Drawn by `camera_node` itself (unchanged, switch `publish_debug_image`): the QR quadrilateral with `QR: <text>`,
sign contours / boxes / circles with `SIGN: ...` and `LIGHT: ...` labels, the zebra-crossing text, the lane corridor fill, the left and right lane points, the steering vector with the
look-ahead point, and the status line `ENV | CON`. Drawn by the GUI on top: the lane centre line from `/lane_offset_v2` (magenta, projected on the ground with the camera pose and
focal length of `robot_geometry.yaml`) and the `/payload_target` text when present.
![Camera](img/run_camera_compressed.png)

The detector boxes of the sign / light detector (`sign_detect.py`) are drawn by `camera_node` into `/camera/image_annotated`, so they show in this view through the compressed topic: accepted boxes as `STOP 0.80 3.2m`, `SPEED ...`, `LIGHT RED ...` (class, score, true distance), and rejected boxes in grey with `x <reason>` while `sign_annotate_rejects` is true. Use the grey reasons to decide which gate to tune ([REAL_ROVER_TUNING_GUIDE.md](../REAL_ROVER_TUNING_GUIDE.md) section 9b).

**Down camera.** Tab `Down camera`: `/camera_down/image_raw/compressed` if it has a publisher, else `/camera_down/image_raw`. It subscribes only while the tab is shown. The magenta line is the lane centre from `/lane_offset_v2`, projected with the `camera_down_*` geometry. No detector boxes: the down camera runs no sign detector. With no publisher the tab says which topics it looked for (the camera driver or `down_camera:=true` is missing). The compressed down topic exists only when the launch runs the JPEG republisher for it (`compress_camera`).

**Sensor-use counters.** The planner counters (`sensor use: cycles=... us_veto=... tape_veto=... narrow_measured=...`, every 30 s and at shutdown) and the lane line (`sensor use (lane_estimator): ...`) are log lines only. There is no panel for them. See them in the terminal of the launch, or with `grep "sensor use"` in the node log under `~/.ros/log`. Field meaning: [REAL_ROVER_TUNING_GUIDE.md](../REAL_ROVER_TUNING_GUIDE.md) section 11e.

### Calibration (run scripts inside the GUI)
Scripts that exist in this checkout, each with what it measures, a form built from its real arguments (the GUI compares them with the script's `--help` and warns when they differ),
a safety note, and a confirmation dialog for every script that drives the rover:

| Script | Moves the rover | Result the GUI can apply |
|---|---|---|
| `tools/calibration/motor_calibration.py` (straight, step, spin) | yes (publishes `/cmd_vel`, limits 0.3 m/s, 1.5 rad/s, 5 s) | `Mean gain k` -> `motor_gain`, `motor_tau` |
| `tools/validation/robust/flow_calib.py` (mode real) | no, you drive | `flow_scale_init` |
| `check_qos_compat.py`, `check_tf_tree.py`, `check_imu_gravity.py`, `check_odom_direction.py` (ros2-troubleshooting skill; path `~/.claude/skills/...`, else `.agents/skills/...`) | no | none |

Not wired in (and why): `tools/bringup/calibrate_kinematics.py` (needs encoder ticks; the rover has none), the two `interactive_arm_*.py` (full-screen keyboard programs),
`s6_estop_watchdog.py` (needs the Gazebo test harness), `tools/real/check_*.py` (real-rover branch only; they are listed when the file exists).

Output streams live (QProcess, `PYTHONUNBUFFERED=1`; `[PASS]` green, `[FAIL]` / ERROR red, WARN / INCONCLUSIVE amber), with elapsed time and a log file in `tools/tuning/logs/` (git-ignored).
The exit code shows as PASS (0), FAIL (1), INCONCLUSIVE (2), or `exit N`. A script that asks for input (the straight test asks for the tape distance, flow_calib asks for Enter at each mark)
gets it from the input line and the Send / Send Enter buttons. **Stop** sends SIGTERM to the script's own process group and SIGKILL after 3 s (an rclpy script keeps running on SIGTERM, so the
kill is normal). **Apply to parameter** appears only for the result lines whose format was read from the script source (a test checks that those print statements still exist): it sets the
value on the live node (the parameters are read at start: restart the node), and Profiles > Export to config keeps it. The scripts run on the machine where the GUI runs, with the same
`ROS_DOMAIN_ID` and sourced environment. All of them use ROS topics only, so in Mode A (laptop) they work over the network; only flashing the Mega and `tools/test_serial.py` need the Pi.
![Calibration](img/run_calibration_live.png)

### Start & stop (no terminal needed)
Buttons for the launch files that exist: `rover_bringup.launch.py` (full stack, can drive), `sensors.launch.py`, `teleop.launch.py` (can drive), `tools/bringup/bench.launch.py`
(wheels off the ground), `simulation.launch.py`, and the PoC bench maps (`poc_bench.py <n>`). The argument form is built from `ros2 launch ... --show-args`, so it shows what the file really has
(for example `arm_enabled` false, `speed_source`, `use_battery_voltage`, `compress_camera`, `camera_jpeg_quality`; there is no `scan_match_enabled` or `rviz` argument on the rover launch: those are node
parameters, see the parameter tabs). A `movers_enabled` launch argument is PLANNED and does NOT exist yet (`--show-args` of the current launch files has none; there is only a TODO hook in `tuner_run.py` so that the form would show it once a launch file declares it). Presets "PoC run", "Bench test wheels up", "Sim" and your own
(saved in `tools/tuning/profiles/start_presets.json`); an argument that the launch file does not have is skipped and reported.
* Each start runs in its own process group (QProcess + `setsid`), with its own live log (ERROR red, WARN amber) and a status line. **Stop** sends SIGINT to that group (`ros2 launch` shuts its nodes down), SIGTERM after 10 s,
  SIGKILL after 5 s more. Only what the GUI started is ever signalled (no pkill, no killall).
* Anything that can drive the motors (full stack, teleop, bench) asks first: wheels off the ground or clear area, E-stop in reach, battery checked, and shows the E-stop state. A stack whose key nodes are already
  live on the domain is not started a second time.
* Closing the GUI asks whether to stop what it started (the output goes to the GUI, so these processes cannot run on). To keep a stack running start it from a terminal or a service.
* **Single node.** Start a node with `ros2 run` and a params file written from the values in the parameter tabs; **Restart node** (also on every parameter tab) stops it and starts it again with the current values,
  so a "restart needed" value takes effect. For a node that belongs to a launch file the GUI does not restart it alone (the launch gives it its arguments and parameter file): restart the launch.
* Starting the rover stack **from a laptop** (start on the Pi via ssh) is not implemented: there is no sshd on the development PC, so it could not be tested. Start it on the Pi in an ssh terminal
  (`ssh -t pi@<ip>`, then `ros2 launch igvc_bringup rover_bringup.launch.py`; `-t` lets Ctrl-C reach the launch) and use the GUI on the laptop for everything else. This command was not run here.
![Start and stop](img/run_start_stop_live.png)

### Guided tuning
![Guided](img/tuner_17_guided.png)

The steps of the tuning guide as a checklist. Each step shows what to do, buttons that jump to its parameters, and the scripts that exist in this checkout
(`motor_calibration.py`, `flow_calib.py`, `check_imu_gravity.py`, `gen_firmware_geometry.py`). **Run in terminal** shows a warning first when the
rover moves. A calibration script opens in the Calibration tab (live output there); other commands run in a small log window. Scripts that exist only on the `real-rover` branch (`tools/real/*`) are greyed out here. Ticks are saved in the active profile file.

### Profiles
![Profiles](img/tuner_18_profiles.png)

* A profile is a ROS 2 parameter file (`node: ros__parameters: ...`). Default folder: `tools/tuning/profiles/` (git-ignored, except `example_profile.yaml`).
* **Save live values to profile** reads every online node and writes all values. **Load profile and apply** sets every value of the file. **Diff profile vs live** lists the differences.
* Progress of the guided tab is saved in the same file, under the name `igvc_tuner` (no node has this name, so `--params-file` ignores it).
* **Export to config ...** compares the live values with `src/igvc_bringup/config/rover_params.yaml`, shows a diff and asks. Changed values go into one block at the end of
  the file, per node; the rest stays byte for byte. A backup goes to `tools/tuning/profiles/backups/`. It refuses when the node already has a hand-written section.

## 4. Fixed points that became parameters

Earlier, these geometry numbers were constants inside the node code. They are now ROS parameters with the same default, read from `robot_geometry.yaml`
(so the file stays the one source). All are read at start: restart the node after a change.

| Node | Parameters | Old constant |
|---|---|---|
| `local_planner_node` | `footprint_length`, `footprint_width`, `lidar_x` | class constants `HALF_L`, `HALF_W`, `LIDAR_X` |
| `local_planner_node` | `tape_view_hfov` (default now from `camera_hfov`) | literal 1.229 |
| `lidar_obstacle_node` | `footprint_length`, `footprint_width`, `lidar_x`, `lidar_self_margin` | read inside `lidar_self_mask()` |
| `dynamic_obstacle_node` | `lidar_x` | literal 0.425 |
| `checkpoint_correction_node` | `lidar_x`, `lidar_z` | `geo('lidar_x')`, `wheel_radius + 0.05` |
| `task_state_machine_node` | `lidar_x` | `geo('lidar_x')` in `obs_cb` |
| `lane_estimator_node` | `lidar_x` (default now from the file) | literal 0.425 |

Left fixed on purpose: the rocker-bogie joint origins in the xacro (visual model only), `grasp_plan.py` `ARM_BASE_X` and the foot-print constants
(read once by pure helper functions, and the arm is off for the PoC), and the fallback self mask in `local_planner_node.py` that is used only when
`igvc_description` is not installed.

## 4b. Using it over a network, over ssh, and without a display on the rover

**Mode A (recommended): the GUI on the team laptop.** The rover needs no screen. The laptop and the Pi use the same `ROS_DOMAIN_ID` on the same subnet; the nodes publish over DDS and the GUI
subscribes. The "Check connection" button on the Connection tab lists the nodes it sees and the discovery settings. Environment variables (checked in `librcl.so` of this Jazzy install):

| Variable | Use |
|---|---|
| `ROS_DOMAIN_ID` | same value on both computers (the bringup guides use 10, ASSUMED) |
| `ROS_AUTOMATIC_DISCOVERY_RANGE` | `SUBNET` (default), `LOCALHOST`, `OFF`, `SYSTEM_DEFAULT` |
| `ROS_STATIC_PEERS` | semicolon separated addresses of the other computer, for a network without multicast. Ignored when the range is `OFF` (rcl prints a note) |
| `ROS_LOCALHOST_ONLY=1` | deprecated but still honoured (rcl says: use the two variables above). Do not set it on one side only |

No multicast (many Wi-Fi networks, some routers): set `ROS_STATIC_PEERS="<Pi IP>"` on the laptop and `ROS_STATIC_PEERS="<laptop IP>"` on the Pi. This setting was not tested here. Firewall: DDS uses UDP; allow
UDP between the two computers (the RTPS default ports start at 7400 plus 250 x the domain id, per the RTPS standard). Test with `ros2 multicast receive` on one side and `ros2 multicast send` on the other.

**Mode B: the GUI on the Pi over `ssh -X` (or `-Y`).** Works when a display is forwarded (`DISPLAY` is set by ssh). The GUI detects an ssh session (`SSH_CONNECTION`) and starts in **light mode**:
no camera, views refreshed every 2 s; untick "Light mode" (top right) or start with `--full` to turn it back on, `--light` to force it. Without any display (`DISPLAY` and `WAYLAND_DISPLAY` empty)
it stops at once with a clear message and exit code 3 instead of a Qt error. The X path was tested with a second X server (Xephyr, `DISPLAY=:9`, simulated ssh session): the GUI starts, prints only one
harmless Qt line (`QSocketNotifier: Can only be used with threads started with QThread`) and ends on SIGTERM. A real `ssh -X` session was not tested (no sshd here).
The GUI ends cleanly on SIGINT and SIGTERM (a test checks it exits within 5 s).

**Camera bandwidth (measured in the simulator, 640 x 360 bgr8).**

| Topic | Per frame | Rate | Bandwidth |
|---|---|---|---|
| `/camera/image_annotated` (raw) | 691 kB | 11 to 13 Hz published (a subscriber measured 4.2 Hz under the simulator load) | about 7.6 to 9 MB/s published; 2.9 MB/s received in the measurement |
| `/camera/image_annotated/compressed` (JPEG quality 80) | 21 kB | 12.9 Hz | 273 kB/s (33 times less per frame) |

Raw is too heavy for Wi-Fi, so with the owner's OK (2026-12-06) the launch files start `image_transport republish raw compressed` (`ros-jazzy-image-transport`, plugin `ros-jazzy-compressed-image-transport`
or the set `ros-jazzy-image-transport-plugins`) behind `compress_camera` (default **true** in `sensors.launch.py`, i.e. on the real rover; **false** in `simulation.launch.py`) with `camera_jpeg_quality`
(default 80, parameter `out.compressed.jpeg_quality` of the republisher). The new topic is in the table of CLAUDE.md section 3. The Camera tab prefers it and falls back to the raw topics.
Command by hand: `ros2 run image_transport republish --ros-args -p in_transport:=raw -p out_transport:=compressed -p out.compressed.jpeg_quality:=80 --remap in:=/camera/image_annotated --remap out/compressed:=/camera/image_annotated/compressed`.

## 5. Troubleshooting

| Symptom | Cause and fix |
|---|---|
| The node list is empty | Different `ROS_DOMAIN_ID` on the two computers. The top bar shows the GUI value. Compare with `echo $ROS_DOMAIN_ID` on the Pi |
| Only some nodes show | Firewall or no multicast on the Wi-Fi. Allow UDP multicast, or try a wired link. `ros2 multicast receive` on one computer and `ros2 multicast send` on the other must work. Do not set `ROS_LOCALHOST_ONLY=1` on one side only |
| A chip is red but the node runs | The node name is different (a launch remap or a namespace). The chip looks for the plain node name |
| `Cannot start ROS 2 (rclpy)` | Start with `tools/tuning/igvc_tuner`, not `python3 igvc_tuner_gui.py` from a shell without ROS |
| A monitor row says `cannot import igvc_msgs` | `install/setup.bash` of the workspace was not sourced (build first) |
| A monitor row stays red but `ros2 topic echo` shows data | A QoS mismatch is possible. Run `python3 .agents/skills/ros2-troubleshooting/scripts/check_qos_compat.py --topic <topic>`. `ros2 topic echo` picks its own QoS and cannot show a mismatch |
| `failed: ... type` on Set | The node holds another type (integer or float). The GUI uses the live type; report it |
| A set value "does nothing" | The row is marked restart needed. Restart the node |
| No terminal opens | Install `xterm`, or copy the command (button Copy) |
| The GUI does not end / ends slowly | It ends on SIGINT and SIGTERM. If it does not, you run an older copy |
| `ERROR: there is no display` | No `DISPLAY`. Use `ssh -X`, or run the GUI on the laptop (Mode A) |
| `/estop` warning | Nothing listens on `/estop`: `serial_bridge_node` is not running. Use the hardware E-stop |

## 6. Test mode and test results

Run from the worktree with the workspace built and sourced. Use `timeout -k 5` for every GUI run.

```bash
QT_QPA_PLATFORM=offscreen ROS_DOMAIN_ID=77 python3 tools/tuning/igvc_tuner_gui.py --selftest \
  --expect local_planner_node,task_state_machine_node,pose_estimator_node --shots-dir docs/bringup/img
```

It lists the nodes, reads all parameters, sets one live parameter and reads it back, saves and loads a profile, applies a geometry change to the live nodes,
saves it to a COPY of the geometry file (diff and `.bak` checked) and writes one screenshot per tab. Run the nodes first, for example
`ros2 run igvc_planning local_planner_node` (no Gazebo).

Against the simulator (domain 78, own Gazebo partition):

```bash
# the real stack: poc_bench starts Gazebo + the stack; start occupancy_grid_mapping_node and slip_detector_node by hand if you want the map and slip plots
IGVC_TEST_DOMAIN=78 IGVC_GZ_PARTITION=tuner_check python3 tools/validation/robust/poc_bench.py 1 --headless --out /tmp/tuner_check &
QT_QPA_PLATFORM=offscreen ROS_DOMAIN_ID=78 timeout -k 5 280 python3 tools/tuning/igvc_tuner_gui.py --simcheck --shots-dir docs/bringup/img
# start / stop from the GUI: node restart, simulator start and stop with the Gazebo lock, three scripts of the Calibration tab, leftovers
QT_QPA_PLATFORM=offscreen ROS_DOMAIN_ID=78 GZ_PARTITION=tuner_runcheck timeout -k 5 700 python3 tools/tuning/igvc_tuner_gui.py --runcheck --lock /tmp/gz.lock --shots-dir docs/bringup/img
```

Run of 2026-12-08 (headless `simulation.launch.py gui:=false compress_camera:=true`, domain 78, 324 catalogue rows): `--selftest` with `--expect local_planner_node,task_state_machine_node,pose_estimator_node` passed (19 PASS lines, 0 FAIL; it needs the nodes running: without them it stops with `service /local_planner_node/get_parameters not available`). A separate rclpy check read every catalogue row from its live node: 301 of 324 present with the catalogue default, 0 missing, 3 differ only because the simulator launch overrides them (`camera_node.lane_enabled` false, `lane_estimator_node.down_camera` true, `local_planner_node.tape_view_down` true: `down_camera` is true in `simulation.launch.py`), and 20 rows were not in that run: `dynamic_obstacle_node` (8 rows; `simulation.launch.py` does not start it while `movers_enabled` is false) and `serial_bridge_node` (12 rows; the simulator runs `simulated_mega_bridge`). Those two nodes were started alone with `ros2 run` (serial bridge with a fake port): 19 of 20 rows equal the catalogue default, the 20th (`port`) was set by the test argument. The Camera tab showed `/camera/image_annotated/compressed` at 28 Hz; no sign was in view at the spawn point, so no detector box was seen in that run. The LiDAR tab with the ultrasonic cones was rendered offscreen with fake ranges (a test hub). It was not checked against the simulator's own `/ultrasonic/*` topics in that run. Nothing here ran on the real rover.

Older run (167 of 178 rows, 2026-12-06): 167 of the 178 catalogue rows were read in that run: the 11 rows of the Serial bridge tab are the likely gap (the simulator runs `simulated_mega_bridge`, not `serial_bridge_node`; 167 + 11 = 178, not checked). 167 catalogue rows read from 9 running nodes and 0 missing (`ros2 param list` agrees); three live sets read back with a separate `ros2 param get`; GUI rates of `/scan`
(10.0 Hz), `/pose` (49.7 Hz) and `/cmd_vel` (10.0 Hz) match `ros2 topic hz` (9.99, 49.48, 9.98); `check_qos_compat.py` exits 0 for all 17 view topics that have a publisher in the simulator;
a node restart from the GUI picked up a changed value (`min_range` 0.2, read back with `ros2 param get`); the simulator started and stopped from the GUI left no process in its group (`pgrep -g`);
the Calibration tab ran `check_qos_compat` (PASS, 0), `check_qos_compat` on a topic without nodes (INCONCLUSIVE, 2) and `check_odom_direction --wait-secs 60`, stopped with Stop (SIGTERM, then SIGKILL).
`/camera/image_raw` and `/payload_target` have no publisher in the simulator (exit 2).
