# Calibration plan, 2026-12-18 (finish before 12:00)

Goal: measure every value the rover still runs on an ASSUMED number, so the PoC L course runs from measured values.
Every item gives the command, what to write down, the PASS rule and the parameter it sets.
The ultrasonics are left out (owner: "dont touch the ultrasonics for now").

**Rules for every step**
- Run the commands on the Pi (`ssh mouse@10.190.65.30`), from `~/igvc-rover`.
- First: `git pull` and `colcon build --symlink-install`.
- Use the bridge from ONE place only: `tools/real/drive_base.sh` OR the full launch, never both. The bridge now refuses a busy port.
- Stop with Ctrl-C in the same terminal. Never use `pkill`.
- Wheels off the ground for every "wheels lifted" step.
- Write every number in the table at the end of this file. Commit it the same day.

```bash
source /opt/ros/jazzy/setup.bash && source ~/igvc-rover/install/setup.bash && cd ~/igvc-rover
```

## Script index (one command per item, each prints one `RESULT` line: paste it to the session)

Read-only (send nothing): `tools/calibration/sensor_check.py`. Motors (need `--confirm`, hard time limits, zero Twist at the end and on Ctrl-C): `tools/calibration/breakaway.py`, `motor_calibration.py`. Each script header has the tape measurements and PASS rule.

| Item | Command |
| :--- | :--- |
| A1 | `python3 tools/calibration/imu_yaw_watch.py --duration 120` |
| A2 | `python3 tools/calibration/imu_yaw_watch.py --duration 90 --mark` |
| A3 | `python3 tools/calibration/sensor_check.py imu-level` |
| A4 | `python3 tools/calibration/sensor_check.py lidar-rate --duration 20` (alone, then again under load) |
| A5 | `python3 tools/calibration/sensor_check.py lidar-yaw` (rover square to a wall at 1 m) |
| A6 | `python3 tools/calibration/sensor_check.py lidar-range --true 1.00`, then `--true 3.00` (true distance from the LiDAR housing front); `lidar-range --fit 1.00:<m1> 3.00:<m3>` gives scale/offset |
| A7 | `python3 tools/calibration/sensor_check.py ultrasonic --duration 15` (hand at 30 cm in front of one sensor at a time; read only) |
| A8 | `python3 tools/calibration/sensor_check.py battery --meter <multimeter V>` (firmware ratio now 4.079) |
| B1 | `python3 tools/calibration/camera_intrinsics.py --camera top --cols 9 --rows 6 --square 0.023` (and `--camera bottom`) |
| B2 | `python3 tools/calibration/camera_mount.py --camera top --board-x 2.00` / `--camera bottom --board-x 0.60` |
| B3 | tape only (see B3) |
| C1 | `python3 tools/calibration/breakaway.py --confirm fwd --speeds 0.03 0.05 0.07 0.10 --duration 3` |
| C2 | `python3 tools/calibration/breakaway.py --confirm rev --speeds 0.05 0.10 0.15 --duration 3` |
| C3 | `python3 tools/calibration/breakaway.py --confirm pivot --rates 0.25 0.35 0.45 0.6 --duration 3` |
| C4 | `python3 tools/calibration/breakaway.py --confirm pivots90 --w 0.5 --turns 4` |
| C5 | `python3 tools/calibration/motor_calibration.py --confirm straight --speeds 0.1 0.2 0.3 --duration 5` |
| C6 | `python3 tools/calibration/motor_calibration.py --confirm drift --v 0.2 --duration 10` (and `--no-hold`) |

Checked 2026-12-18 on the PC with fake topics (sensor_check: all six commands; breakaway: argument limits and the `--confirm` refusal only). NOT run on the Pi or the rover; breakaway's motion paths are untested live.

## Schedule

| Time | Block | Items |
| :--- | :--- | :--- |
| 08:00-08:45 | A. Rover still, no motion | A1-A5 |
| 08:45-09:30 | B. Cameras (bench, no motion) | B1-B3 |
| 09:30-10:30 | C. Motors on the floor (2 m clear) | C1-C6 |
| 10:30-11:15 | D. Course geometry, tape only | D1-D3 |
| 11:15-12:00 | E. Course runs | E1-E3 |

The IMU A/B test (A1-A3) runs first. Its result decides the IMU mode for all the later runs.

---

## A. Rover still (no motion)

Terminal 1 for all of block A: `bash tools/real/drive_base.sh` (IMU driver + bridge).
For the B mode (no magnetometer): `GAME_RV=1 bash tools/real/drive_base.sh`.

**A1. IMU heading drift at rest, both modes.**
- Command (terminal 2), once with `drive_base.sh` and once with `GAME_RV=1`:
  `python3 tools/calibration/imu_yaw_watch.py --duration 120`
- Record: the `RESULT` line, for each mode.
- PASS: change below 0.5 deg in 120 s.
- Sets: `game_rotation_vector` (together with A2).

**A2. IMU heading with the motor current on (wheels lifted), both modes.** This is the important one: the magnetometer sits near six motors.
- Command: `python3 tools/calibration/imu_yaw_watch.py --duration 90 --mark`
- In terminal 3, run teleop and press Enter in terminal 2 at each change:
  1. 10 s still;
  2. 10 s forward;
  3. 10 s still;
  4. 10 s spin left;
  5. 10 s spin right;
  6. 10 s still.
- Record: the yaw change at each MARK, for each mode.
- PASS: the body does not turn, so the yaw must not move more than 1 deg when the motors start or stop.
- Decision:
  - If the magnetometer mode jumps and the game mode does not, set `game_rotation_vector: True` in `src/igvc_bringup/launch/sensors.launch.py` (line with `game_rotation_vector`) and in `drive_base.sh`.
  - This is the owner's decision (it was set to the magnetometer mode on 2026-12-15).

**A3. IMU level (quick recheck).**
- Command: `ros2 topic echo /imu/data --once`, and look at the planner log in E1.
- PASS: there is no `LiDAR scan IGNORED` warning on flat floor.
- Sets: `mount_pitch` (0.064 now), `scan_tilt_gate_deg` (3.0).

**A4. LiDAR rate, alone and under the full load.**
- Command:
  1. Alone: `ros2 launch igvc_bringup sensors.launch.py`, then `python3 tools/real/check_topic_rates.py --window 20`.
  2. Under load: during E1, run `ros2 topic hz /scan` and `top` (look at the CPU %).
- Record: `/scan` mean rate, the longest gap, and the CPU % of each node.
- PASS: 10 Hz, no gap above 0.5 s. Run 2 of 2026-12-17 logged `No /scan for 1.0 s` three times just after the corner.
- Sets: if it fails under load, the first suspect is the camera nodes. Turn them off for the PoC runs (`down_camera:=false`, `top camera` off).

**A5. LiDAR mount yaw.**
1. Put the rover square to a long straight wall, 1.0 m away, front facing the wall. Square it with the tape: left and right front corners at the same distance to the wall (within 0.5 cm).
2. Command (prints the wall angle from the scan):

```bash
python3 - <<'EOF'
import math, numpy as np, rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
rclpy.init(); n = rclpy.create_node('wall_angle'); out = []
n.create_subscription(LaserScan, '/scan', lambda m: out.append(m), qos_profile_sensor_data)
while len(out) < 20: rclpy.spin_once(n, timeout_sec=0.2)
a = []
for m in out:
    r = np.asarray(m.ranges); t = m.angle_min + m.angle_increment * np.arange(r.size)
    ok = np.isfinite(r) & (np.abs(t) < math.radians(25)) & (r > 0.2) & (r < 3.0)
    x, y = r[ok] * np.cos(t[ok]), r[ok] * np.sin(t[ok])
    s, c = np.polyfit(y, x, 1); a.append(math.degrees(math.atan(s)))
print('wall angle in the scan: %.2f deg (0 = LiDAR square to the body), spread %.2f deg' % (np.mean(a), np.std(a)))
EOF
```

- Record: the wall angle.
- PASS: within ±1 deg.
- Sets: a mount yaw for the LiDAR. If the angle is above 1 deg, tell the session; it needs a code change.

## B. Cameras (bench, rover still)

Checkerboard: the printed A4 board, squares 2.3 cm, 9 x 6 inner corners (`--cols 9 --rows 6 --square 0.023`; count the inner corners before you start).

**B1. Intrinsics, each camera.**
- Command: `python3 tools/calibration/camera_intrinsics.py --camera top --cols 9 --rows 6 --square 0.023`, then the same with `--camera bottom`.
- Record: the RMS error, fx, fy, and the horizontal field of view.
- PASS: RMS below 0.5 px.
- Sets: the camera info files, and the `camera_hfov` / `camera_down_hfov` in `robot_geometry.yaml`.

**B2. Mount pose, each camera.**
- Command: put the board flat on the floor and measure `--board-x` from the middle of the axles. Then:
  - `python3 tools/calibration/camera_mount.py --camera top --board-x 2.00`
  - `python3 tools/calibration/camera_mount.py --camera bottom --board-x 0.60` (the bottom camera faces straight down: put the board under it)
- Record: height, pitch, roll and yaw, and the ground error.
- PASS: the tool exits 0 (ground error under 2 cm).
- Sets: `camera_z`, `camera_pitch`, `camera_down_z`, `camera_down_pitch` in `robot_geometry.yaml` (now NOT measured).

**B3. Tape cross-check.**
- Measure with the tape: the lens heights above the floor, top and bottom, and the bottom camera's ground footprint (where the image edges fall on the floor).
- PASS: agrees with B2 within 1 cm.

## C. Motors on the floor (2 m clear, flat floor)

Terminal 1: `bash tools/real/drive_base.sh`, with the IMU mode chosen in A2. Every motion step needs `--confirm`.

**C1. Breakaway, forward.**
- Command: `python3 tools/calibration/motor_calibration.py --confirm straight --speeds 0.03 0.05 0.07 0.10 --duration 4`
- Record: the lowest speed at which the rover rolls, and the tape distance for each speed.
- Sets: the lowest useful creep speed. Run 2 showed the reverse-commit moving only 0.03-0.08 m on a -0.15 m/s command, so slow commands may not move the rover.

**C2. Breakaway, reverse.**
- Command: teleop at 0.05, 0.10 and 0.15 m/s backwards, about 3 s each.
- Record: whether it moves, and the tape distance.
- PASS: -0.15 m/s moves at least 0.35 m in 3 s.
- Sets: the reverse-commit speed in the planner. If it fails, tell the session.

**C3. Pivot breakaway.**
- Command: `python3 tools/calibration/motor_calibration.py --confirm spin --w 0.25 --duration 4`, then `--w 0.35`, `0.45` and `0.6`.
- Record: the measured rate and the gain (measured / commanded) for each.
- PASS: the rover turns at least 70 % of the commanded rate.
- Sets: `heading_min_w` in `rover_params.yaml`, set to the lowest PASS rate (0.4 now, ASSUMED). This is the corner pivot.

**C4. Four 90 deg pivots, return error.**
- Command: teleop four right turns of about 90 deg (watch `imu_yaw_watch.py`). Mark the floor under the front centre first.
- Record: the IMU heading change against the real heading (a tape line on the floor), and the position shift of the mark.
- PASS: the heading error is below 3 deg after 360 deg.

**C5. Speed gain at 0.1, 0.2 and 0.3 m/s.**
- Command: `python3 tools/calibration/motor_calibration.py --confirm straight --speeds 0.1 0.2 0.3 --duration 5`
- Record: the tape distance against the commanded distance.
- PASS: within 5 %.
- Sets: `MOTOR_SPEED_GAIN` in the Mega `config.h` (1.31 now) if it is outside 5 % at 0.2.

**C6. Straight drift.**
- Command: `python3 tools/calibration/motor_calibration.py --confirm drift --v 0.2 --duration 10`, then the same with `--no-hold`.
- Record: the tape sideways offset after 2 m, the imbalance %, and the hold steering.
- PASS: with the hold, sideways less than 5 cm over 2 m.

## D. Course geometry (tape only)

**D1. Start pose.**
- Choose the start: the rover centre on the leg-1 centre line, the back axle on a floor mark.
- Square the rover to the walls: measure from the left wall to the left wheels at the front and the back axle. They must agree within 1 cm (1 cm over 0.80 m = 0.7 deg).
- Record: the distance to each wall at the start.
- Why: the start heading becomes the course axis. A 2 deg start error is 0.25 m off at 7 m.

**D2. Leg 1.**
- Measure along the centre line, from the start mark:
  - the distance to the end wall;
  - the distance to the leg-2 centre line;
  - the path width every 1 m;
  - the position of every box that sticks out more than 5 cm from the wall line.
- Record: the numbers in the table.
- Sets: the corner waypoint `[x, 0]` in `tools/real/routes/poc_l_route.yaml`.
  - The leg-2 centre line is at x = (distance to the end wall) - (leg-2 width / 2).
  - Run 2's map put the leg-2 outer wall at about x 6.9 in odom, so the route's 7.0 m was ON the wall.

**D3. Leg 2.**
- Measure: the length from the corner to the finish, the width every 1 m, and the finish point.
- Sets: the finish waypoint `[x, -L]`.

## E. Course runs

**E1. Straight between the walls, no obstacle, leg 1 only.**
- Command: a route with one waypoint at the leg-1 end minus 1.5 m:
  `ros2 launch igvc_bringup rover_bringup.launch.py params_file:=$HOME/rover_params_obstacle.yaml route_file:=<that route>`
- Record:
  - the tape: sideways offset from the centre line and along-track position at the stop;
  - the log: the last `/pose`.
- PASS: sideways below 0.15 m, along-track error below 3 %.
- This run separates the drift sources:
  - a constant angle from the start means start squaring (D1);
  - a growing angle means IMU drift (A1-A2);
  - a distance error means the speed gain (C5).

**E2. L course, no obstacle.**
- Watch the corner: stop, pivot on the spot, then leg 2.
- The log must show `heading goal: creep stalled ... turning on the spot here` (or the rover reached the goal), and no `turn on the spot blocked`.
- PASS: reaches the finish, no wall contact.

**E3. L course with the obstacle** (gap of at least 0.85 m beside it).
- PASS: passes the obstacle and reaches the finish.

After every run: copy the map with `scp mouse@10.190.65.30:~/.ros/igvc_maps/map_*.csv .` and keep the terminal log.

---

## Results table (fill in)

| Item | Value | PASS? | Parameter set |
| :--- | :--- | :--- | :--- |
| A1 rest drift, magnetometer mode | measured 2026-12-18: -0.02 deg in 120 s = -0.009 deg/min, 100 Hz (start -67.40 deg). Mode not stated by owner; assumed default (magnetometer) | PASS (<0.5 deg) | `game_rotation_vector` (with A2) |
| A1 rest drift, game mode | measured 2026-12-18: +0.04 deg in 120 s = +0.019 deg/min, 100 Hz (start -179.91 deg) | PASS (<0.5 deg) | `game_rotation_vector` (with A2) |
| A2 yaw jump, motors on/off, magnetometer mode | owner 2026-12-18: PASS. Run was hand-lifted by people (yaw wandered -3..+5 deg, so the trace is NOT conclusive); not repeated on blocks | PASS (owner call) | `game_rotation_vector` unchanged |
| A2 yaw jump, motors on/off, game mode | | | |
| A4 /scan rate alone / full stack, longest gap | alone, measured 2026-12-18: 9.95 Hz over 20 s, longest gap 0.20 s, 720 points/scan; full-stack run not done yet | alone PASS | |
| A5 LiDAR wall angle | measured 2026-12-18: -0.43 deg (sd 0.22, 33 scans) | PASS (within 1 deg) | no change needed |
| A3 IMU level roll / pitch | | | `mount_pitch` |
| A6 LiDAR range 1 m / 3 m (true vs median) | measured 2026-12-18: true 1.000 -> median 0.990 (-1.0 cm); true 3.000 -> 3.012 (+1.2 cm); sd 0.002. Opposite signs, no scale trend: within tape error. The suspected ~6 % LiDAR scale error is NOT present | PASS | none |
| A7 ultrasonics: topics live, hand at 30 cm | measured 2026-12-18: NO messages on all five /ultrasonic/* topics (run with the bridge state unknown). Bridge publishes only on Mega frame 0x05 | FAIL, open | none (read only) |
| A8 battery: reported vs meter, new ratio | | | `BATTERY_DIVIDER_RATIO` |
| C3 pivot gain / lowest turning rate (breakaway.py) | | | |
| B1 top camera: RMS, HFOV | | | |
| B1 bottom camera: RMS, HFOV | | | |
| B2 top camera: z, pitch | | | `camera_z`, `camera_pitch` |
| B2 bottom camera: z, pitch | | | `camera_down_z`, `camera_down_pitch` |
| C1 forward breakaway speed | | | |
| C2 reverse 0.15 m/s distance in 3 s | | | |
| C3 pivot gain at 0.25 / 0.35 / 0.45 / 0.6 | | | `heading_min_w` |
| C4 heading error after 4 x 90 deg | | | |
| C5 speed gain 0.1 / 0.2 / 0.3 | | | `MOTOR_SPEED_GAIN` |
| C6 drift with hold / without hold | | | |
| D1 start: wall distances front / back | | | |
| D2 leg 1: end wall, leg-2 centre, widths | | | route corner |
| D3 leg 2: length, widths | | | route finish |
| E1 sideways / along-track at stop | | | |
| E2 L course, no obstacle | | | |
| E3 L course, obstacle | | | |

---

## Changes from 2026-12-17 (real rover, L course)

| Commit | Change | Why (run, symptom) | Verified |
| :--- | :--- | :--- | :--- |
| 3748885 | `serial_bridge_node` refuses a serial port another process holds | L run 1: `drive_base.sh` was still running; two bridges reset the Mega 16 times | unit test; refusal not seen live |
| cfdfd78 | IMU `mount_pitch` 0.064 rad | L run 2: level rover read 3.10 deg pitch; the 3 deg tilt gate dropped every scan and the rover hit the obstacle | Pi: level rover reads 0.03 deg |
| 43091ec | planner warns while the tilt gate drops scans | the drop was silent in L run 2 | unit tests |
| 432bba6 | planner paused at COMPLETED | L run 3: escape moves after the finish | state-machine tests; not seen live |
| 5f2aff9 | a route waypoint with `yaw=<deg>` is a heading waypoint (stop, turn on the spot) | run 1 of the evening: the corner was a jerky arc | tests; run 2 showed it did NOT turn (next row) |
| this commit | planner, heading waypoints (route corners):<br>1. A heading goal counts as reached when the final creep stalls within 0.30 m for 1.5 s; then the rover turns on the spot.<br>2. If the turn is blocked, it backs up straight at -0.15 m/s (at most 0.5 m) until the turn is free.<br>3. The turn's clearance check covers only the turn still needed (it checked a 3 s rollout = 70-140 deg, and blocked the last degrees next to a wall).<br>4. New parameter `heading_min_w` (0.25 sim, 0.4 real rover, ASSUMED).<br>State machine: a `yaw=` corner is accepted within 0.85 m once the heading is reached (room for the back-up). | run 2: the creep stopped 0.17 m short of the corner (end wall ahead), the turn never started, and leg 2 began facing the wall. That caused the side-flipping detours and the failed reverses | full test suite; closed-loop check of the real `local_planner_node` with a kinematic rover in a ray-cast L corner: stall at 0.18 m, back-up, 74 deg turn in about 1.5 s, leg 2 on the centre line, min body-wall gap 8.9 cm. NOT run on the rover |
| this commit | `drive_base.sh` `GAME_RV=1`; `tools/calibration/imu_yaw_watch.py` | for the IMU A/B test (A1, A2) | syntax only; not run on the Pi |

**Run 2 (2026-12-17) findings, open:**
- **Leg-2 position:** the saved map puts the leg-2 outer wall at about x = 6.9 m in odom, but the route has the leg-2 centre at x = 7.0. So either the course is shorter than 7 m to the centre line, or the odometry is about 0.8 m off by the corner. D2 and E1 decide which.
- **Wall angles:** the leg-1 walls in the map are not parallel (fits of -5 deg and +6 deg, 8-20 cm scatter). The map is too smeared to separate start error from heading drift. E1 decides.
- **IMU mode:** the IMU runs the magnetometer Rotation Vector. Motor current can pull the heading; A2 checks it.
- **Reverse:** `reverse-commit` moved 0.03-0.08 m of 0.35-0.40 m three times. Reverse at -0.15 m/s may be below breakaway on this floor; C2 checks it.
- **No /scan:** three `No /scan for 1.0 s` stops after the corner; A4 checks it.
