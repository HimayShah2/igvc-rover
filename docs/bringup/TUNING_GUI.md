# Tuning GUI (`tools/tuning/igvc_tuner`)

A desktop program for the whole team. It reads and sets the parameters of the running nodes, shows the key topics, walks through
[REAL_ROVER_TUNING_GUIDE.md](../REAL_ROVER_TUNING_GUIDE.md), edits the rover geometry and sensor mounts, and keeps profiles.
Nobody has to edit YAML by hand or remember a parameter name.

**Status.** Tested only against test nodes on a PC (ROS_DOMAIN_ID 77, no Gazebo, no rover). Not tested over a network to the real rover.
Screenshots below come from stand-in nodes and a small synthetic publisher for `/imu/data`, `/scan`, `/vo_speed` and `/battery_voltage`.

## 1. Install

```bash
sudo apt install python3-pyqt5 python3-yaml
```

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
| Localization | 26 | 22 |
| Planner | 36 | 15 |
| Lane | 37 | 11 |
| Obstacles / movers | 16 | 13 |
| Signs & state machine | 35 | 26 |
| Serial bridge | 11 | 11 |

Total 178 parameters, 114 need a restart. Most planner limits (`max_v`, `max_w`, `safety_margin`, `goal_tolerance`,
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

### Guided tuning
![Guided](img/tuner_10_guided.png)

The steps of the tuning guide as a checklist. Each step shows what to do, buttons that jump to its parameters, and the scripts that exist in this checkout
(`motor_calibration.py`, `flow_calib.py`, `check_imu_gravity.py`, `gen_firmware_geometry.py`). **Run in terminal** shows a warning first when the
rover moves. Scripts that exist only on the `real-rover` branch (`tools/real/*`) are greyed out here. Ticks are saved in the active profile file.

### Profiles
![Profiles](img/tuner_11_profiles.png)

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

## 5. Troubleshooting

| Symptom | Cause and fix |
|---|---|
| The node list is empty | Different `ROS_DOMAIN_ID` on the two computers. The top bar shows the GUI value. Compare with `echo $ROS_DOMAIN_ID` on the Pi |
| Only some nodes show | Firewall or no multicast on the Wi-Fi. Allow UDP multicast, or try a wired link. `ros2 multicast receive` on one computer and `ros2 multicast send` on the other must work. Do not set `ROS_LOCALHOST_ONLY=1` on one side only |
| A chip is red but the node runs | The node name is different (a launch remap or a namespace). The chip looks for the plain node name |
| `Cannot start ROS 2 (rclpy)` | Start with `tools/tuning/igvc_tuner`, not `python3 igvc_tuner_gui.py` from a shell without ROS |
| A monitor row says `cannot import igvc_msgs` | `install/setup.bash` of the workspace was not sourced (build first) |
| A monitor row stays red but `ros2 topic echo` shows data | A QoS mismatch is possible. Run `python3 ~/.claude/skills/ros2-troubleshooting/scripts/check_qos_compat.py --topic <topic>`. `ros2 topic echo` picks its own QoS and cannot show a mismatch |
| `failed: ... type` on Set | The node holds another type (integer or float). The GUI uses the live type; report it |
| A set value "does nothing" | The row is marked restart needed. Restart the node |
| No terminal opens | Install `xterm`, or copy the command (button Copy) |
| `/estop` warning | Nothing listens on `/estop`: `serial_bridge_node` is not running. Use the hardware E-stop |

## 6. Test mode

```bash
QT_QPA_PLATFORM=offscreen ROS_DOMAIN_ID=77 python3 tools/tuning/igvc_tuner_gui.py --selftest \
  --expect local_planner_node,task_state_machine_node,pose_estimator_node --shots-dir docs/bringup/img
```

It lists the nodes, reads all parameters, sets one live parameter and reads it back, saves and loads a profile, applies a geometry change to the live nodes,
saves it to a COPY of the geometry file (diff and `.bak` checked) and writes one screenshot per tab. Run the nodes first, for example
`ros2 run igvc_planning local_planner_node` (no Gazebo).
