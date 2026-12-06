# Real-rover branch (`real-rover`)

This branch is for testing and deploying on the REAL rover (Raspberry Pi 5 + one Arduino Mega 2560).
It does not need the simulator. Autonomy code is the same as on `master`.

## What is different from `master`

| Item | `master` | `real-rover` |
|---|---|---|
| `src/igvc_simulation/` | built | kept, but holds `COLCON_IGNORE`: `colcon` skips it (no Gazebo, no `ros_gz`, no `simulated_mega_bridge`) |
| `rover_bringup.launch.py` | starts `rviz2` always (the `rviz` argument was ignored) | `rviz:=false` by default, works as the argument says |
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
* [Wiring harness](../bringup/WIRING_HARNESS.md): wiring (the old ESP32-era wiring guide is archived).
* [Mega firmware README](../../firmware/mega_controller/README.md): build and flash.
* [Bring-up kit](../../tools/bringup/README.md) and [calibration steps](../../tools/bringup/CALIBRATION.md).

## Documents of this branch

* [DEPLOY.md](DEPLOY.md): set up a Pi 5.
* [BRINGUP_AND_TEST.md](BRINGUP_AND_TEST.md): first power-on and PoC test procedure.
* [ROUTE_AND_MAP.md](ROUTE_AND_MAP.md): how to write the real route file, pass it, and enable the LiDAR landmark fix after a survey. The simulator course and maps are NOT used on this branch.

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
* The launch starts all nodes with no hardware. The Mega port and the LiDAR port are missing there: the nodes report it and retry.
* Everything marked ASSUMED in the other two documents.
