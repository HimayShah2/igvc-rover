# PoC round: work plan for 2026-12-18 and 2026-12-19 (pack-up 21:30 on the 19th)

Goal: the rover solves the PoC round map and its five tasks, reliably, 3 runs out of 3.

**Companion documents**
- [FIELD_COMMANDS.md](FIELD_COMMANDS.md): every command, copy-paste.
- [CALIBRATION_PLAN_2026-12-18.md](CALIBRATION_PLAN_2026-12-18.md): the measurements A1-E3.
- [CODE_AUDIT_2026-12-18.md](CODE_AUDIT_2026-12-18.md): patchwork found in the code, what was fixed, what waits.

**Sources**
- The GUJCOST Robofest 6.0 IGVC guidelines (PoC section).
- The PoC map drawing (12 x 8 m active field), as on 2026-12-14.
- The owner's two-day list (2026-12-18).

---

## 1. The PoC round: tasks, marks, map, what does it

| # | PoC task (rulebook) | Marks | Where on the map (route frame: START centre = 0,0, +x east) | What does it in our stack | Route to test it alone | State on 2026-12-18 |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| 1 | Autonomous straight navigation: move a set distance, stop accurately at the point | Navigation Control 20 | START -> 01 NAV STOP, 4.0 m straight | pose estimator (IMU yaw + motor model), planner, `dwell=4` hold | `poc_t1_straight_stop.yaml` | short straights OK; long-distance drift NOT verified |
| 2 | Terrain: ramp, uneven surface, no manual help | Terrain 20 | 03 RAMP x 3.8-7.0 (3.2 m, +150 mm, two slopes and a flat top), UNEVEN x 1.6-3.1 (30 mm), y 2.8, driven west | IMU tilt gate (`scan_tilt_gate_deg` 3), open-loop drive | `poc_t2_ramp.yaml` | NOT tested on the rover |
| 3 | Obstacle detection and avoidance: detect a stationary obstacle, avoid it, resume the path | Obstacle 20 | 02 STATIC BOX 0.6 x 0.6 x 0.8 m on the straight line at x about 6.2-6.8 | LiDAR -> planner rollouts + detour, back to the line | `poc_t3_static_box.yaml` | verified on the rover 2026-12-17 (L course) |
| 4 | Traffic signal recognition (any one of STOP / left / right / speed limit / signal) and act | Traffic Sign 15 | 04 STOP sign at (5.5, 6.2), path y 5.4, driven east | top camera -> `camera_node` (octagon detector) -> `/qr_detection` -> SM stop hold 3 s | `poc_t4_stop_sign.yaml` | NOT tested on the rover. **The top camera was not started in any real run so far** (fixed tonight, see the audit) |
| 5 | Controlled parking: detect the zone, park inside the marking, stop completely | Parking 15 | 05 PARK box 2.5 x 2.0 m, centre (8.8, 5.4) | SM PARKING state (0.08 m, 0.10 rad); optional bottom-camera zone edge | `poc_t5_park.yaml` | NOT tested on the rover |
| - | System integration, innovation | 5 + 5 | whole map | full route | `competition_2026_route_live_avoid.yaml` | sim only |

Full-map routes (`tools/real/routes/`):
- **`competition_2026_route_live_avoid.yaml`: use this one.** The route runs straight through the box line, so the sensors must detect and avoid the box. That is what task 3 asks.
- `competition_2026_route.yaml`: fallback. It has four planned detour waypoints round the box, so the rover passes the box without detecting it. That is the "special case" kind of solution.
- `competition_2026_map.yaml`: the venue map. It holds the hard 12 x 8 m boundary and the soft walls (for `map_file`).

**Gazebo check of the PoC map, 2026-12-18 00:33-00:38** (`comp_bench.py centre`, the real-rover nodes, the competition world; clean run: 0 leftover processes):

| Judge row | live-avoid route | original route (planned detours) |
| :--- | :--- | :--- |
| mission completed | PASS, 149 sim-s | PASS, 154 sim-s |
| static box 02 (gap >= 0.02 m) | PASS 0.109 m (detected live) | PASS 0.254 m |
| ramp sides (gap >= 0.02 m) | PASS 0.264 m | **FAIL 0.001 m** |
| hard boundary | PASS 0.17 m | PASS 0.48 m |
| NAV STOP (inside, still 4 s) | PASS, 0.279 m from the box centre | PASS, 0.315 m |
| STOP sign | PASS, halted once (first read 5.7 m out) | PASS |
| PARK (inside the box) | PASS, 0.043 m from the centre, heading -0.5 deg | PASS, 0.047 m, 2.2 deg |
| max pitch on the ramp | 7.1 deg | 7.1 deg |

This is the simulator, not the venue: it shows the logic solves the map, not that the real rover will.

All numbers come from the drawing, NOT a survey. On site, measure the real positions and correct the route (CALIBRATION_PLAN D1-D3).

## 2. The owner's list: what applies to this rover

| Item of the list | Applies? | What it means here |
| :--- | :--- | :--- |
| **1a** Strip `sleep()` hacks, cooldowns, special-case ifs | Partly | No blocking sleeps exist in any node (audit D). The special-case strings are not on the PoC route path (audit B). Stripping them 2 days before the PoC is more risk than gain: **after the competition** (audit G). Done tonight: the STOP hold/cooldown became parameters; the planned box detour was replaced by live avoidance. |
| **1b** Single writer of motor commands | Yes, mostly true already | Only `serial_bridge_node` talks to the Mega. Planner and SM share `/cmd_vel` through `/planner_pause`. Two known gaps (STOP hold, parking edge, audit E). Watch for a stutter in tasks 4 and 5. |
| **1c** All magic numbers in one config file | Partly | Tunables that are parameters live in `rover_params.yaml`. About 30 planner/SM numbers are still in code (audit C): they move after the PoC. For the field, `tools/real/make_test_params.sh` builds the test file, so **field retuning = edit config only**. |
| **2a** BNO085 yaw stable under motor load; Game Rotation Vector | Yes | CALIBRATION_PLAN A1-A2 (`imu_yaw_watch.py`, `GAME_RV=1`). The owner decides the mode from the numbers. |
| **2b** Left/right deadband and base speed | Yes | C1-C3, C6. There is no per-side trim in the Mega (both sides get the same duty map); `MOTOR_MIN_DUTY` is 0.0 (no deadband compensation). If C6 shows a constant pull, that is a firmware change: ask first. |
| **2c** "Yaw PID" and flow scale | Adapted | There is no separate heading PID: the planner steers to the goal from the IMU yaw every 0.1 s. Heading hold is tuned by the planner, not by PID gains. The MTF-02P flow sensor cannot track this floor (2026-12-17), so it is OFF and the distance comes from the motor model (speed gain measured 2026-12-17). A 10-12 m tape line checks the distance error (E1). |
| **3a** Pitch gate so the ramp face is not a wall | Yes, exists | `scan_tilt_gate_deg` 3.0: LiDAR scans are ignored while \|pitch\| or \|roll\| > 3 deg, with a warning in the log. **The ultrasonics are NOT gated** (owner: do not touch them now). Test whether they stop the rover at the ramp foot. |
| **3b** Uphill feedforward, downhill speed cap | Check first | Neither exists (drive is open loop). `max_v` 0.2 in the test params caps downhill too. Drive the ramp in teleop at 0.2 m/s first: if it stalls uphill, raise the cap for the ramp or set a minimum duty (firmware, ask first). |
| **3c** Optical flow over the ramp crests | No | Flow is off. Instead: check the pose does not jump at the crests (`bag_to_csv.py` pose.csv). |
| **3d** (from the drawing) Real ramp slope | Yes, new | The repo assumed 2.7 deg (150 mm over 3.2 m). The drawing shows two slopes and a flat top, so each slope is about 150 mm over about 1.2 m = **about 7 deg**. Measure it. On a 7 deg slope the LiDAR is ignored on both slopes (by design). The ramp pose fix (`pitch_on_deg` 3.5) only fires if the slope is above 3.5 deg. |
| **4a** Lock exposure / white balance, test across light | Yes | The camera log shows `unknown control 'exposure_auto'`, `'white_balance_temperature_auto'`, `'focus_auto'`: the driver uses old V4L2 names, so it sets nothing. Check with `v4l2-ctl --list-ctrls` and set the new names by hand (FIELD_COMMANDS 6). |
| **4b** N-frame persistence, latched stop | Yes, exists | STOP needs 2 reads within 0.8 s (`sign_confirm_count`, `sign_confirm_window_s`) and a 5-frame consensus filter. The stop is latched for `stop_hold_s` (3 s), then ignored for `stop_cooldown_s` (15 s). |
| **4c** Latency and braking distance | Check | The stop triggers when the sign is 0.35-0.75 m away. At 0.2 m/s with the Mega decel ramp (2 duty/s), braking takes about 0.03 m. Pi image latency is not measured: watch the stop position. |
| **5a** Obstacle regression after cleanup | Yes | Task 3 route three times, plus the L-course corner once. |
| **5b** 3 consecutive full runs | Yes | Full-map route, if the space allows. Otherwise the five task routes back to back. |
| Telemetry CSV logger | Yes | `tools/real/record_run.sh` (ros2 bag, MCAP) + `tools/real/bag_to_csv.py` (CSV + summary). Tested on the laptop. |
| Git tags per milestone | Yes | Tag on the laptop, push, pull on the Pi (FIELD_COMMANDS 9). |

## 3. Schedule

Rules:
- Do the no-motion work (IMU, LiDAR, cameras) while the mechanical team is still on the chassis.
- One change at a time; write each result in the CALIBRATION_PLAN table.
- Record every run (`record_run.sh`).
- A milestone is done only with its exit check passed and its tag pushed.

### Day 1: Friday 2026-12-18

| Time | Block | Steps (IDs from CALIBRATION_PLAN) | Exit check |
| :--- | :--- | :--- | :--- |
| 08:30-09:00 | Start | `git pull`, build, `make_test_params.sh`, `rover_check`, a 30 s test recording | build OK, all topic rates OK, the bag exports |
| 09:00-11:30 | No motion (parallel with the mechanical fixes) | A1-A2 IMU A/B, A4 LiDAR rate, A5 LiDAR mount, B1-B3 cameras (both), camera controls (4a). Laptop: read the Gazebo comp_bench result of tonight | IMU mode chosen; camera RMS < 0.5 px; `v4l2-ctl` controls known |
| 11:30-13:00 | Obstacle regression | task 3 route x3 (box 2.5 m ahead), L corner x1 | 3/3 pass round the box and back to the line, no contact; corner turns on the spot. **Tag `v1-clean-baseline`** |
| 13:45-15:45 | Motors | C1-C6: breakaway forward / reverse / pivot, speed gain, 2 m drift with and without hold | `heading_min_w` and the creep speed set from data |
| 15:45-18:45 | Long-distance drift + stop accuracy | D1 start squaring; task 1 route x3 (4 m, stop error by tape); then a 10-12 m straight x3 (E1) | stop error < 0.15 m; 10 m sideways < 0.3 m. **Tag `v2-drift-locked`** |
| 19:30-22:30 | Ramp | measure the ramp (slope, length, flat top); teleop up and down at 0.2 m/s; then task 2 route x3, recorded | no stall, no false stop at the foot (ultrasonics!), no pose jump at the crests |
| 22:30-24:00 | Ramp sign-off | 3 more clean task-2 runs; batteries on charge | 3/3. **Tag `v3-ramp-locked`** |

### Day 2: Saturday 2026-12-19 (hard stop 21:30)

| Time | Block | Steps | Exit check |
| :--- | :--- | :--- | :--- |
| 08:30-11:30 | Camera tasks | STOP sign: task 4 route x5 (sign 0.8 m left of the path). Parking: task 5 route x3 (bay marked with tape) | STOP 5/5 halts 3 s, no false stop elsewhere; parked fully inside, stopped |
| 11:30-13:00 | Lighting sweep | task 4 in sun, shade and a shade-to-sun edge; set the camera controls; thresholds in config only | 5/5 in each light. **Tag `v4-camera-locked`** |
| 13:45-16:45 | Buffer + combined | spill-over from day 1; then the full-map live-avoid route (or the task routes back to back if no 12 x 8 m space) | full sequence once without help |
| 16:45-18:15 | Config only, then freeze | last parameter changes; at 18:15 no more code | **Tag `v5-comp-rc`** |
| 18:30-20:30 | 3 x full run | 3 consecutive runs, no restart of nodes between them except the launch itself, no config edits | 3/3 with zero manual intervention. If one fails: roll back to the last green tag, never patch |
| 20:30-21:30 | Sign-off + backup | copy the Pi repo, `~/runs`, `~/rover_params_test.yaml` and the route files to the laptop and a USB stick; check connectors, strain relief, E-stop; pack the chargers, multimeter, zip ties, fuses | backup listed in this file |

## 4. Known risks (watch these first)

1. **Top camera:** it never ran on the rover before tonight's launch fix. Check at 08:30 that `/camera/image_raw` publishes (`rover_check --camera`).
2. **Ultrasonics on the ramp:** they are not tilt-gated. A front sensor can see the ramp face and veto the drive. If that happens, the decision is the owner's (rule: "dont touch the ultrasonics for now").
3. **Ramp slope about 7 deg** (from the drawing): uphill stall at 0.2 m/s is possible (open-loop drive, no deadband compensation).
4. **Drift over the full map:** about 35 m of route with motor-model distance only. The pose error grows with distance; place the rover exactly at the start (D1) and keep the start heading square.
5. **Detour side flip-flop** (audit F): seen on 2026-12-17. If it returns in task 3, try `wp_stuck_s: 8.0`, then `rev_commit_max_tries: 1`, one at a time, through `make_test_params.sh EXTRA=...`.
6. **Parking pause toggle** (audit E): watch for a stutter at the bay.

## 5. Results log

Write the date, time, git tag, route, params file, bag folder and the pass/fail with numbers after every run.

| When | Tag | Route | Params | Bag | Result |
| :--- | :--- | :--- | :--- | :--- | :--- |
| | | | | | |
