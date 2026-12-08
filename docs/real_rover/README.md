# Real-rover branch (`real-rover`)

## What this branch is

The branch for putting the code on the REAL rover (Raspberry Pi 5 + one Arduino Mega 2560).
It is `master` plus a few guards so that the simulator course and the simulator maps can never drive the real rover.
It does not need the simulator. The autonomy code is the same as on `master`.

**Nothing on this branch has run on the real rover yet.** No hardware was available when it was made. Everything here was run only on a development PC without the rover: the build, the unit tests, the launch (all nodes start; the Mega and the LiDAR are missing there), and the check scripts without hardware. Items that were not seen are marked ASSUMED or UNVERIFIED in these documents.

## Start here (on the Pi)

1. Install ROS 2 Jazzy and the packages: [DEPLOY.md](DEPLOY.md) sections 1 and 2.
2. Pull and build:
   ```bash
   git clone -b real-rover https://github.com/HimayShah2/igvc-rover.git ~/igvc-rover && cd ~/igvc-rover
   source /opt/ros/jazzy/setup.bash
   colcon build --symlink-install
   source install/setup.bash
   ```
   (Already cloned: `git fetch origin && git switch real-rover && git pull`.) `src/igvc_simulation/` holds `COLCON_IGNORE`, so `colcon` skips it.
3. A ROUTE FILE IS REQUIRED. This branch sets `require_route: true`. Without `route_file:=<your.yaml>` the state machine logs an ERROR, stays IDLE and sends zero `/cmd_vel`: the rover does not move. Format and how to pass it: [ROUTE_AND_MAP.md](ROUTE_AND_MAP.md).
4. THE LIDAR POSITION FIX IS OFF (`scan_match_enabled: false`) and `landmark_map.yaml` is an empty template. Turn it on only after you survey the real venue ([ROUTE_AND_MAP.md](ROUTE_AND_MAP.md) section 4). Until then the pose comes from the IMU heading and the speed estimate only, so it drifts.
5. Follow the bring-up and test procedure in order, with the wheels off the ground at first: [BRINGUP_AND_TEST.md](BRINGUP_AND_TEST.md).
6. Tune the values on the rover with the tuning GUI: start it with `tools/tuning/igvc_tuner` (guide: [TUNING_GUI.md](../bringup/TUNING_GUI.md)); the values to measure, in order, are in the [real-rover tuning guide](../REAL_ROVER_TUNING_GUIDE.md). The GUI was tested only against the simulator and test nodes, not on the real rover.

## What is different from `master`

| Item | `master` | `real-rover` |
|---|---|---|
| `src/igvc_simulation/` | built | kept, but holds `COLCON_IGNORE`: `colcon` skips it (no Gazebo, no `ros_gz`, no `simulated_mega_bridge`) |
| `rover_bringup.launch.py` | starts `rviz2` always (the `rviz` argument was ignored) | `rviz2` is off by default. Note: `rover_bringup.launch.py` passes `rviz:=false` to `display.launch.py` as a fixed value, so `rviz:=true` on its command line does NOT start it; start RViz on the laptop instead |
| `rover_bringup.launch.py` arguments | `checkpoint_file` default `checkpoint_map.yaml` | new: `route_file` (default empty), `scan_match_enabled` (default `false`), `landmark_map` (default: the empty template). `checkpoint_file` default is empty and unused |
| `rover_params.yaml` | no real-rover section | `require_route: true`, `scan_match_enabled: false`, `planner_traversable_zones: [0, 0, 0, 0]` (the node default is the simulator ramp), and `UNMEASURED` marks on values that were fitted in Gazebo |
| `config/landmark_map.yaml` | simulator arena (generated) | empty template (`segments: []`, `circles: []`) |
| `config/poc_routes/` (simulator benchmark routes and maps) | present | removed |
| `tools/real/` | not present | hardware check scripts (see `BRINGUP_AND_TEST.md`) |
| `docs/real_rover/` | not present | this documentation |

Facts checked in the repo:
* No real package (`igvc_bringup`, `igvc_control`, `igvc_localization`, `igvc_perception`, `igvc_planning`, `igvc_description`, `igvc_msgs`, `sllidar_ros2`, `bno08x_ros2_driver`) imports or depends on `igvc_simulation`.
* The real launch files do not use `igvc_simulation`. Nodes use the wall clock (`use_sim_time` is not set to true anywhere in the real launch files or `rover_params.yaml`).
* `arm_enabled` defaults to `false` (PoC runs without the arm). Switch it on with `arm_enabled:=true`.
* The simulation test tools under `tools/validation/robust/`, `tools/sim/`, `tools/simulation/` need `igvc_simulation`. They do not work on this branch. Run them on `master`.

## Existing documents (not copied here)

* [Real-rover tuning guide](../REAL_ROVER_TUNING_GUIDE.md): values to measure on the rover, in order.
* [Mega protocol](../mega_protocol.md): UART frames.
* [Wiring harness](../bringup/WIRING_HARNESS.md): wiring.
* [Tuning GUI](../bringup/TUNING_GUI.md): the desktop tuning program (`tools/tuning/igvc_tuner`).
* [Pi setup](../bringup/SETUP_RASPBERRY_PI.md) and [bring-up guide](../bringup/BRINGUP_GUIDE.md): the longer general guides (written for `master`; where they differ from this folder, this folder is for this branch).
* [Mega firmware README](../../firmware/mega_controller/README.md): build and flash.
* [Bring-up kit](../../tools/bringup/README.md) and [calibration steps](../../tools/bringup/CALIBRATION.md).

## Quick start on the Pi (2 commands)

```bash
git clone -b real-rover https://github.com/HimayShah2/igvc-rover.git ~/igvc-rover && cd ~/igvc-rover
bash tools/real/install_rover.sh      # packages, v4l2_camera, udev, groups, build, ~/.bashrc
```
Log out and in once. Then every shell has the rover environment (`tools/real/rover_env.sh`: ROS_DOMAIN_ID, route, cameras). Type `rover_help`: `rover_dry` (start, no route, no motion), `rover_start` (start with the route in `IGVC_ROUTE`), `rover_estop` / `rover_clear`, `rover_check`, `rover_build`, `rover_gui` (laptop). Set the values at the top of `tools/real/rover_env.sh` once. Not yet run on the Pi.

## Documents of this branch

* [DEPLOY.md](DEPLOY.md): set up a Pi 5.
* [BRINGUP_AND_TEST.md](BRINGUP_AND_TEST.md): first power-on and PoC test procedure.
* [ROUTE_AND_MAP.md](ROUTE_AND_MAP.md): how to write the real route file, pass it, and enable the LiDAR landmark fix after a survey. The simulator course and maps are NOT used on this branch.
* [DEPLOY_DAY_CHECKLIST.md](DEPLOY_DAY_CHECKLIST.md): one-page checklist for the deploy day, in order.
* [LAUNCH_TREE.md](LAUNCH_TREE.md): the deployment command and every node it starts.

## Keep the branch in sync with `master`

```bash
git fetch origin
git switch real-rover
git merge origin/master
```
After the merge:
1. Check that `src/igvc_simulation/COLCON_IGNORE` still exists: `ls src/igvc_simulation/COLCON_IGNORE`. If not, `touch` it and commit.
2. Build: `source /opt/ros/jazzy/setup.bash && colcon build --symlink-install`.
3. Check that no real package now uses the simulator: `grep -rn igvc_simulation src --include=*.py --include=*.xml --exclude-dir=igvc_simulation`. The result must be empty (the generated landmark YAML files only name a world file in a comment: that is fine).
4. Run `python3 tools/real/check_serial_ports.py` on the Pi.

Do not merge `real-rover` into `master`. Changes to autonomy code go to `master` first, then merge `master` here.

## Not verified (no rover hardware was available when this branch was made)

* Every hardware check script was run only without hardware (it must exit 1 or 2 then). A pass on the real rover is not yet seen.
* The launch starts all nodes with no hardware (seen on the development PC on 2026-12-06 with `enable_lidar:=false`: 13 node processes started, the state machine logged `no route given`, `serial_bridge_node` logged `Could not open Arduino Mega port /dev/ttyMEGA`). On Ctrl+C `camera_node` ended with exit code 1 (`rcl_shutdown already called`): a shutdown message, not seen to affect a run. With `enable_lidar:=true` and no LiDAR, `sllidar_node` is restarted every 2 s.
* Everything marked ASSUMED in the other two documents.
