# Code audit: special cases and AI patchwork on the real-rover path (2026-12-18)

The code was built with AI over many simulator runs. This audit lists what is patchwork (special cases, Gazebo numbers, overlapping recoveries) and what is generic.

**How the audit was made**
- A read-only pass over the planner, state machine, serial bridge, pose estimator, camera / LiDAR / zone-edge nodes and the Mega firmware (subagent, 2026-12-18 00:30).
- The headline items were checked again by hand.
- Nothing was run for this audit, except where the table says "fixed + checked".

Abbreviations:
- **PLN** = `src/igvc_planning/igvc_planning/local_planner_node.py`
- **SM** = `src/igvc_planning/igvc_planning/task_state_machine_node.py`

Classes:
- **REMOVE**: special case or sim-only code.
- **PARAMETERIZE**: keep the logic, move the number to `rover_params.yaml`.
- **KEEP**: legitimate.
- **RISKY**: needs a regression run before any change.

## A. Fixed tonight (2026-12-18, before the field day)

| Finding | Fix | Checked |
| :--- | :--- | :--- |
| `rover_bringup.launch.py` did not declare or pass `top_camera_usb` to `sensors.launch.py`. The 2026-12-17 launch command also did not set it, and the log shows only the bottom camera starting. **The STOP sign (PoC task 4) could not be seen.** | Declared `top_camera_usb` and `top_camera_device` and passed them on. | Launch test: with `top_camera_usb:=true` the top camera driver is in the launch (`usb_cam` is not installed on the laptop, so the launch stops there; the Pi has it). |
| The corner back-up (added 2026-12-17) reversed with only a body-clearance check. The 160 deg LiDAR has no rear view. | Same rear checks as the other reverse moves: `_rear_unsafe` + `_recovery_ok`. | Unit tests + closed-loop corner check (see the run log). |
| The STOP sign hold (3 s) and cooldown (15 s) were hard-coded tick counts (SM:669, SM:961). | Parameters `stop_hold_s` 3.0 and `stop_cooldown_s` 15.0 (same values). | Unit tests. |
| The full-map route drives round box 02 through 4 planned "Detour" waypoints, so the rover passes the box without detecting it. The PoC asks to "detect, avoid, resume". | New route `competition_2026_route_live_avoid.yaml`: one waypoint on the straight line past the box. The sensors do the avoiding. | Gazebo `comp_bench centre`, 2026-12-18: live-avoid PASS on every judge row (box gap 0.109 m); the original route fails the ramp-side margin (0.001 m). |
| The run recorder had no camera-event or pose-fix topics. | `record_run.sh` adds `/qr_detection`, `/checkpoint_correction`, `/zone_edge`, `/zone_edge_arm`. | Recorder self-test on the laptop. |

## B. Special cases keyed on waypoint description strings (SM)

The planner never reads the description. Behaviour switches on words in the route description.

| String | What it switches | Class | Real PoC route uses it? |
| :--- | :--- | :--- | :--- |
| `yaw=<deg>` | heading waypoint: stop, turn on the spot (SM:1035-1045, `_approach_yaw` SM:1626) | KEEP: the generic mechanism | yes: corners, parking |
| `dwell=<s>` | stand still N s (`WP_HOLD`) | KEEP | yes: Nav Stop |
| `depth=<m>` | box depth for the zone-edge stop point | KEEP | yes |
| `Nav Stop` | arms the zone-edge detector near the box | KEEP | yes |
| `Parking Bay` | PARKING state (0.08 m, 0.10 rad); default yaw +x | KEEP (write `yaw=` explicitly) | yes |
| `Parking Approach` | heading waypoint, yaw 0 | REMOVE later; route writes `yaw=0` too | yes, with `yaw=0` |
| `Bridge Entry` | heading waypoint, yaw tolerance 0.12 rad instead of 0.26 (sim bridge) | PARAMETERIZE | no |
| `Tunnel Entry` | heading waypoint, yaw 0 | REMOVE (use `yaw=`) | no |
| `Payload Approach` / `Payload Station` | yaw fixed at -pi/2 or pi; payload stage (arm only) | REMOVE for the PoC (arm off) | no |
| `Decision Zone Entry` | QR decision zone; timeout falls back to RIGHT | KEEP for the finale only | no |
| `Branch`, `Branch ... Entry` | pass-through rules from the sim signpost layout (0.4 m cap, "S9 run 11") | REMOVE | no |
| `Home` | no pass-through | REMOVE (generic last-waypoint rule exists) | no |

The built-in sim course table (SM:199-254) cannot drive the real rover (`require_route: true`). It is dead code; leave it until after the competition.

**Rule for the PoC:** the PoC routes use only `yaw=`, `dwell=`, `depth=`, `Nav Stop`, `Parking Approach`, `Parking Bay`. None of the REMOVE strings are on the real path, so they cannot change what the rover does.

## C. Hard-coded numbers that a field tuner may need (not ROS parameters)

The planner declares 172 parameters. `rover_params.yaml` overrides only a few, so almost all planner numbers are Gazebo-fitted node defaults.

| Number | Where | Meaning | Class |
| :--- | :--- | :--- | :--- |
| 6.0 s / 0.15 m | PLN:3224-3236 | stall timer that starts escape / detour | PARAMETERIZE |
| 1.5 m, 3.5 s, 60-100 deg | PLN:3240-3260 | escape leg | PARAMETERIZE |
| `DETOUR_HOLD_S` 14, `DETOUR_LEAN` 1.3 rad | PLN:2278 | detour | PARAMETERIZE |
| early detour lean 0.4, 8 s block, `HALF_L + 2.0` trigger | PLN:3270-3317, 3452 | early detour | PARAMETERIZE |
| `BACKOFF_*` 0.2-1.5 m, 3 cycles, 6 s commit | PLN:2287-2294 | back-off | PARAMETERIZE |
| `HOLD_RELAX/BACKOFF/ESCAPE_S` 5 / 9 / 14 | PLN:1534 | stop ladder | PARAMETERIZE |
| closing reflex 0.15 m, 0.7 m, 1.2 s | PLN:3564 | back off from a closing obstacle | PARAMETERIZE |
| `rev_v` -0.15 m/s | PLN:713 | every reverse move | PARAMETERIZE (needs the C2 breakaway result) |
| heading back-up 0.5 m, stall 0.30 m / 1.5 s, turn stop 6 deg | PLN:3103-3165 | corner turn | PARAMETERIZE |
| `APPROACH_CAP_V` 0.3 / `APPROACH_CAP_M` 1.5 | PLN:2514 | slows near static obstacles | PARAMETERIZE |
| scan range cap 5.0 m | PLN:1813 | planner LiDAR range | PARAMETERIZE |
| waypoint tol 0.35 / 0.30, corner 0.85, yaw tol 0.26 / 0.12 | SM:1034-1045 | arrival | PARAMETERIZE |
| parking creep 0.08 / 0.03 / 0.12-0.3, settle 10 ticks | SM:1230-1255 | parking | PARAMETERIZE |
| `_stop_extrapolate` 0.2 m/s | SM:683 | STOP-sign range extrapolation | PARAMETERIZE |
| SM tick counters (decision timeout, wait counters) | SM | assume a 10 Hz loop | PARAMETERIZE (to seconds) |
| STOP red HSV H 0-12 / 168-180, S >= 90 | `sign_detect.py:86` | STOP sign colour | PARAMETERIZE (lighting!) |
| `MOTOR_MIN_DUTY` 0.0 | Mega `config.h:125` | no deadband compensation | PARAMETERIZE after C1 / C3 |

Gazebo-fitted values that ARE parameters but were never measured (`rover_params.yaml` "UNMEASURED: fitted in Gazebo"):
- `icr_x`, `motor_gain`, `motor_tau`, `motor_turn_k`, `nominal_voltage`;
- `flow_q_min`, `flow_sigma`, `flow_model_sigma`, `flow_timeout`;
- `lane_half_width`, `lane_soft_cap_m`, `qr_code_side_m`, zone HSV;
- the camera intrinsics and mounts in `robot_geometry.yaml`.

These are measured in the calibration plan.

## D. Blocking calls

- No `time.sleep`, no busy wait, no blocking service wait in any node callback.
- The Mega has `delay(50)` x4 only in `imuStart()` (boot / IMU re-init). It is not used: the IMU is on the Pi.
- CPU load (`plan_step` 10 Hz rollouts, camera decode) is not measured on the Pi. A late timer stretches the SM tick counters silently. The work plan checks it (`top`, `/scan` gaps).

## E. Who commands the motors

- Only `serial_bridge_node` writes to the Mega (frame `0x10`). It has no clamp and no stale check. The Mega has the 500 ms watchdog, the E-stop and the slew.
- `/cmd_vel` writers on the real launch: `local_planner_node` and `task_state_machine_node`. No sim bridge, dashboard or teleop is started by `rover_bringup`.
- Single writer: the SM pauses the planner (`/planner_pause`) in `WP_HOLD`, `DYNAMIC_STOP`, grasp, COMPLETED and PARKING inside 0.2 m.
- **Gap 1:** the traffic stop (STOP sign) and the decision zone do NOT pause the planner. Both nodes publish: the SM publishes zero and moves the goal to the rover pose, and the planner then also holds. It is not a fight in practice (both say stop), but it is not single-writer. Fix after the PoC: pause in those states (RISKY, it touches the park / grasp pause logic).
- **Gap 2:** PARKING switches the pause on and off around 0.2 m every tick. Watch for a stutter at the bay (PoC task 5).

## F. Overlapping recoveries in the planner

These run inside RECOVERY with no common lock:
- escape waypoint (6 s stall);
- detour (blocked corridor, 14 s);
- early detour (static obstacle within 2 m);
- detour side re-pick;
- reverse-commit (nose gap < 0.35 m);
- back-off (stop ladder at 9 s);
- closing reflex;
- the heading-turn back-up.

The SM waypoint slide (`wp_stuck_s` 5 s) acts on the same stall as the planner's 6 s timer.

The likely cause of the "Detour side changed" flip-flop seen on 2026-12-17:
- the 1.3 rad lean turns the nose, so the obstacle crosses the body axis in base_link;
- the re-pick rule then fires on the rover's own lean;
- `side_lock` is set only by reverse-commit, not by detours.

Config-only ways to reduce the overlap (no code; test on the rover before the competition):

| Parameter | Effect | Risk |
| :--- | :--- | :--- |
| `wp_stuck_s: 8.0` (above the planner's 6 s) | the SM waits for the planner's own recovery first | low |
| `rev_commit_max_tries: 1` | at most one reverse-commit per obstacle | low |
| `side_hold_s` larger | detour side holds longer | medium (slalom cases) |
| `early_detour: false` | only the stall detour | medium: slower round box 02 |

Apply them only if the box test (PoC task 3) shows the flip-flop on the real rover. Change one parameter at a time, and write each change in the results table.

## G. After the competition (do NOT do before)

- Remove the sim course table and the `Branch` / `Payload` / `Tunnel` / `Home` string cases.
- Rewrite the detour side logic with one lock for all recoveries.
- Move the numbers of section C into `rover_params.yaml`.
- Make the planner pause in traffic stop and decision zone (single writer everywhere).
- Convert the SM tick counters to seconds.
- `comp_mission.py` / `comp_bench.py`: when the simulator fails to start, the rover nodes stay running and pollute the next run (2026-12-18: 20 leftover nodes made two runs invalid). The crash path (`UnboundLocalError: scans`, comp_mission.py about line 150) must stop the nodes. On the real-rover branch the sim needs a scratch build (the package has `COLCON_IGNORE` here).
- Bring CLAUDE.md up to date (footprint 0.98 x 0.71 m vs the 0.954 x 0.733 m it states; MD20Amp drivers; IMU on the Pi).
