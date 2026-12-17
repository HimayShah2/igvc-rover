# Field commands (PoC, 2026-12-18 / 19)

Copy-paste commands for every step of [POC_WORK_PLAN_2026-12-18_19.md](POC_WORK_PLAN_2026-12-18_19.md).

**Pi:** `ssh mouse@10.190.65.30`, repo `~/igvc-rover`.
**Laptop:** repo `~/igvc-real-rover`, branch `real-rover`.

**Safety rules**
- One terminal per job.
- Stop a job with Ctrl-C in its own terminal. Never use `pkill` or `killall`.
- Never run `drive_base.sh` and the full launch at the same time: two bridges reset the Mega. The bridge now refuses a busy port.
- Before every motion command: a hand on the E-stop.

## 0. Every new terminal (Pi)

```bash
source ~/igvc-rover/tools/real/rover_env.sh
```

- This sources ROS and the workspace, and sets `ROS_DOMAIN_ID` 10.
- It defines `rover_start`, `rover_dry`, `rover_check`, `rover_estop`, `rover_clear`, `rover_help`.
- Use the same `ROS_DOMAIN_ID` on the laptop.

## 1. Morning start (Pi)

```bash
cd ~/igvc-rover && git pull --ff-only && colcon build --symlink-install 2>&1 | tail -3
source ~/igvc-rover/tools/real/rover_env.sh
bash ~/igvc-rover/tools/real/make_test_params.sh        # -> ~/rover_params_test.yaml (max_v 0.2, flow off); run again after every pull
```

Test params with extra overrides, for example a slower speed or one recovery change:

```bash
MAX_V=0.15 bash ~/igvc-rover/tools/real/make_test_params.sh
EXTRA="wp_stuck_s: 8.0" bash ~/igvc-rover/tools/real/make_test_params.sh
```

## 2. Sanity checks (no motion)

```bash
python3 ~/igvc-rover/tools/real/check_serial_ports.py         # Mega + LiDAR ports present, nobody holds them
rover_dry                                                     # terminal 1: full stack, NO route = no motion
rover_check --camera                                          # terminal 2: /scan, /imu/data, /battery_voltage, /camera/image_raw rates. Exit 0 = OK
python3 ~/igvc-rover/tools/real/lidar_term.py                 # LiDAR picture in the terminal
python3 ~/igvc-rover/tools/real/check_estop.py                # wheels OFF the ground: /estop -> Mega -> back
```

- **PASS:** `rover_check` exits 0, and `/camera/image_raw` is listed. The top camera never ran before 2026-12-18.
- Stop `rover_dry` with Ctrl-C.

## 3. Calibration (CALIBRATION_PLAN A-C)

```bash
bash ~/igvc-rover/tools/real/drive_base.sh                    # terminal 1: IMU + bridge only (magnetometer IMU mode)
GAME_RV=1 bash ~/igvc-rover/tools/real/drive_base.sh          #   or: IMU without the magnetometer (A/B test)
python3 ~/igvc-rover/tools/calibration/imu_yaw_watch.py --duration 120          # A1, rover still
python3 ~/igvc-rover/tools/calibration/imu_yaw_watch.py --duration 90 --mark    # A2, Enter marks motor on/off (teleop in terminal 3)
ros2 run teleop_twist_keyboard teleop_twist_keyboard          # terminal 3: teleop (j = forward, l = back, i = turn CCW, , = turn CW on this rover)
python3 ~/igvc-rover/tools/calibration/motor_calibration.py --confirm straight --speeds 0.03 0.05 0.07 0.10 --duration 4   # C1 breakaway
python3 ~/igvc-rover/tools/calibration/motor_calibration.py --confirm spin --w 0.25 --duration 4                         # C3 pivot (then 0.35 0.45 0.6)
python3 ~/igvc-rover/tools/calibration/motor_calibration.py --confirm straight --speeds 0.1 0.2 0.3 --duration 5          # C5 speed gain
python3 ~/igvc-rover/tools/calibration/motor_calibration.py --confirm drift --v 0.2 --duration 10                        # C6 drift (also --no-hold)
python3 ~/igvc-rover/tools/calibration/camera_intrinsics.py --camera top --cols 9 --rows 6 --square 0.023                # B1 (and --camera bottom)
python3 ~/igvc-rover/tools/calibration/camera_mount.py --camera top --board-x 2.00                                       # B2 (bottom: --board-x 0.60)
```

The teleop key map above is the one seen on this rover on 2026-12-17.

## 4. PoC task runs (Pi)

For every run:
1. Terminal 1: the launch.
2. Terminal 2: the recorder.
3. Ctrl-C both after the run (recorder first).

The variables pick the route; `rover_start` adds the camera and map arguments from `rover_env.sh`.

```bash
# terminal 2, start it right after the launch (label = task + try):
bash ~/igvc-rover/tools/real/record_run.sh t1_try1
CAMERA=1 bash ~/igvc-rover/tools/real/record_run.sh t4_try1        # camera tasks: adds the compressed images
```

| Task | Set-up on the floor | Terminal 1 |
| :--- | :--- | :--- |
| 1. Straight + stop | rover on the start mark, square to the line (D1); stop mark 4.0 m ahead | `IGVC_AXIS_FIXES=false IGVC_ROUTE=~/igvc-rover/tools/real/routes/poc_t1_straight_stop.yaml rover_start params_file:=$HOME/rover_params_test.yaml` |
| 1b. Long drift | copy `poc_t1_straight_stop.yaml` to `~/routes/drift12.yaml` and set x 12.0 (12.8 m of free floor) | `IGVC_AXIS_FIXES=false IGVC_ROUTE=~/routes/drift12.yaml rover_start params_file:=$HOME/rover_params_test.yaml` |
| 2. Ramp + uneven | rover 1.5 m before the ramp foot, centred, facing up; edit x in the route to the measured ramp end | `IGVC_AXIS_FIXES=false IGVC_ROUTE=~/igvc-rover/tools/real/routes/poc_t2_ramp.yaml rover_start params_file:=$HOME/rover_params_test.yaml` |
| 3. Static box | box near face 2.5 m ahead on the line, 1.5 m free on one side | `IGVC_AXIS_FIXES=false IGVC_ROUTE=~/igvc-rover/tools/real/routes/poc_t3_static_box.yaml rover_start params_file:=$HOME/rover_params_test.yaml` |
| 4. STOP sign | 0.45 m STOP board 3.0 m ahead, 0.8 m left of the line, board centre about the camera height | `IGVC_AXIS_FIXES=false IGVC_TOP_CAMERA_USB=true IGVC_ROUTE=~/igvc-rover/tools/real/routes/poc_t4_stop_sign.yaml rover_start params_file:=$HOME/rover_params_test.yaml` |
| 5. Parking | 2.5 x 2.0 m bay marked with tape, entry edge 2.0 m ahead | `IGVC_AXIS_FIXES=false IGVC_ROUTE=~/igvc-rover/tools/real/routes/poc_t5_park.yaml rover_start params_file:=$HOME/rover_params_test.yaml` |

`IGVC_AXIS_FIXES=false` keeps the bottom camera and the zone-edge pose fixes off. They need the real zone tape colour first (section 6). The default in `rover_env.sh` is true.

**What to watch in the log**

| Task | Line(s) | Meaning |
| :--- | :--- | :--- |
| 1 | `Reached: Nav Stop`, then `Waypoint hold finished` | the 4 s dwell ran |
| 2 | `LiDAR scan IGNORED: IMU tilt above scan_tilt_gate_deg` | normal on the slopes only. On flat floor it means the IMU mount is off (A3) |
| 2 | `us_veto` count rising at the foot | an ultrasonic sees the ramp face |
| 3 | `static obstacle ahead: lean past it`, then `Detour ended` | the box was detected and passed. A long run of `Detour side changed` is the flip-flop (audit F) |
| 4 | `Perception Event` / `Traffic` lines in the camera and state-machine logs; `Traffic stop duration completed. Resuming NAVIGATE.` | the sign was seen and the 3 s hold ran |
| 5 | parking state lines; the rover stands still at the end | parked |

## 5. Full PoC map (12 x 8 m, or the real venue)

```bash
IGVC_ROUTE=~/igvc-rover/tools/real/routes/competition_2026_route_live_avoid.yaml \
IGVC_MAP_FILE=~/igvc-rover/tools/real/routes/competition_2026_map.yaml \
IGVC_AXIS_FIXES=false IGVC_TOP_CAMERA_USB=true \
rover_start params_file:=$HOME/rover_params_test.yaml
```

- Rover on the START box centre, facing +x (east on the drawing), squared (D1).
- The map file adds the hard field boundary and the soft walls.
- The fallback route with planned detours: `competition_2026_route.yaml`.
- The route numbers come from the drawing: correct them from the survey (CALIBRATION_PLAN D2-D3) before the competition run.
- For the competition itself: decide `max_v` (0.2 in the test file) from the day-1 results. Time bonus is only +5.

## 6. Cameras: controls and colours

```bash
v4l2-ctl --list-devices
v4l2-ctl -d /dev/video_top --list-ctrls          # names on this kernel, e.g. auto_exposure, white_balance_automatic, exposure_time_absolute
v4l2-ctl -d /dev/video_down --list-ctrls
v4l2-ctl -d /dev/video_top --set-ctrl=auto_exposure=1 --set-ctrl=exposure_time_absolute=150   # lock exposure (use the names --list-ctrls prints)
v4l2-ctl -d /dev/video_top --set-ctrl=white_balance_automatic=0                                 # lock white balance
```

- The launch log warnings `unknown control 'exposure_auto'` (and `white_balance_temperature_auto`, `focus_auto`) mean the driver used the old names and set nothing.
- Set the controls by hand AFTER the launch: the driver may reset them when it starts.
- A respawned driver may reset them again (not checked).

Zone tape colour (only if the zone-edge fixes are used):

```bash
ros2 service call /zone_edge_node/learn_colour std_srvs/srv/Trigger "{}"
```

- Put the tape in front of the bottom camera first.
- Copy the logged HSV range into `zone_hsv_low` / `zone_hsv_high` in `rover_params.yaml` (commit), then rerun `make_test_params.sh`.

Laptop live view and parameter tuning (same `ROS_DOMAIN_ID`):

```bash
source ~/igvc-real-rover/tools/real/rover_env.sh && rover_gui
```

## 7. After every run

```bash
python3 ~/igvc-rover/tools/real/bag_to_csv.py ~/runs/<folder>     # CSVs + summary: distance, heading change, max pitch, longest /scan gap
ls -t ~/.ros/igvc_maps/ | head -1                                  # obstacle map the planner saved at Ctrl-C
```

Copy to the laptop (on the laptop):

```bash
rsync -av mouse@10.190.65.30:runs/ ~/igvc_runs/ && rsync -av mouse@10.190.65.30:.ros/igvc_maps/ ~/igvc_runs/maps/
```

Write the result line in POC_WORK_PLAN section 5.

## 8. Stop and E-stop

| What | How |
| :--- | :--- |
| Stop now | hardware E-stop switch (latches the Mega) |
| Software E-stop / clear | `rover_estop` / `rover_clear` (release the switch first) |
| End a run | Ctrl-C in the launch terminal. The Mega watchdog zeroes the motors 0.5 s after the last command |
| Shut the Pi down | `sudo shutdown -h now` (wait for the green LED to stop before cutting power) |

## 9. Milestone tags (laptop) and rollback (Pi)

```bash
cd ~/igvc-real-rover && git tag v1-clean-baseline && git push origin v1-clean-baseline        # laptop, after the exit check passes
cd ~/igvc-rover && git fetch --tags && git checkout v1-clean-baseline && colcon build --symlink-install   # Pi: roll back to a green tag
cd ~/igvc-rover && git checkout real-rover && git pull --ff-only                               # Pi: back to the branch
```

Tags: `v1-clean-baseline`, `v2-drift-locked`, `v3-ramp-locked`, `v4-camera-locked`, `v5-comp-rc`.

## 10. Simulator check of the PoC map (laptop, Gazebo, one run at a time)

The sim package has `COLCON_IGNORE` on this branch (the Pi never builds it). Build a copy outside the repo once:

```bash
S=~/simws && rm -rf $S && mkdir -p $S/src && cp -r ~/igvc-real-rover/src/igvc_simulation $S/src/ && rm $S/src/igvc_simulation/COLCON_IGNORE
cd $S && source /opt/ros/jazzy/setup.bash && source ~/igvc-real-rover/install/setup.bash && colcon build --symlink-install
```

Then, in each terminal that runs the bench:

```bash
cd ~/igvc-real-rover && source /opt/ros/jazzy/setup.bash && source install/setup.bash && source ~/simws/install/setup.bash
ps -eo pid,cmd | grep -E "igvc-real-rover/install/igvc_|gz sim" | grep -v grep    # must print nothing before a run
python3 tools/validation/robust/comp_bench.py centre                                                    # original route
COMP_ROUTE=$PWD/tools/real/routes/competition_2026_route_live_avoid.yaml python3 tools/validation/robust/comp_bench.py centre   # live-avoid route
```

- The judge rows: mission completed, box / ramp / pole clearance, boundary, NAV STOP inside and still, STOP-sign halt, PARK inside.
- Runs take the Gazebo lock themselves.

## 11. Trouble

| Symptom | Cause / fix |
| :--- | :--- |
| `serial_bridge_node: ... held by PID ...`, port refused | another bridge runs (`drive_base.sh`?). Stop it with Ctrl-C in its terminal |
| Mega resets every few seconds | two programs open the Mega port. Same fix |
| `No /scan for 1.0 s: holding still` | LiDAR USB or CPU load. Check `ros2 topic hz /scan` and `top`. Try the run without the cameras |
| `LiDAR scan IGNORED` on flat floor | IMU pitch/roll offset > 3 deg: check the `mount_pitch` (A3) |
| Rover stays IDLE, `no route given` | `IGVC_ROUTE` path wrong (`rover_start` checks it) |
| `/camera/image_raw` missing | `IGVC_TOP_CAMERA_USB=true`? `/dev/video_top` exists (`ls -l /dev/video_top`)? |
| Corner: `turn on the spot blocked ... no room to back up` | no room behind or beside: the turn is accepted after the timeout. Move the corner waypoint 0.3 m back from the wall |
| Detour flips left/right many times | audit F: `EXTRA="wp_stuck_s: 8.0"`, then `rev_commit_max_tries: 1` |
| `RCLError: failed to shutdown` tracebacks at Ctrl-C | harmless: the nodes call `rclpy.shutdown()` twice on Ctrl-C |
