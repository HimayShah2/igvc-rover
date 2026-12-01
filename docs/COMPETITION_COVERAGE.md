# Competition status: what is done, what is left, how to continue

Last updated 2026-11-28. Read with [HANDOVER.md](HANDOVER.md) (per-stage numbers and open problems) and [DECISIONS.md](DECISIONS.md) (why).

## 0. The honest summary

- **Everything below is simulation only** (headless Gazebo Harmonic against ground truth). **Nothing has run on the real rover, the Raspberry Pi 5 or the Arduino Mega.** The rover is not built yet; most parts are not bought.
- In simulation the full mission passes (S9 2/2), and most single stages pass. The weak points are: moving obstacles at patrol speed, ramps steeper than 35 deg, the underpass, returning to the lane after a cone, the boundary corner case, and endurance (no result).
- Many numbers are **ASSUMED** because the rulebook text we have does not give them: fence layout, payload size/colour/pedestal height, holding area, underpass geometry, ramp friction, real slopes. Each one is marked in the tables.
- The hardware has **no wheel encoders**. The real-rover speed estimate (motor model, optional flow sensor) is tested only in simulation, and the flow sensor is not bought.
- Target set by the team: the rover must do the UNION of the PoC task list and the PoC scored stages. The bonus (RL navigation) is out of scope.

Status words: **PASS** = ran and passed in simulation. **PARTIAL** = some cases pass, some fail or are not tested. **FAIL** = ran and failed. **GAP** = not tested.

## 1. Competition requirements

| # | Requirement (source) | Evidence (suite, result, date) | Status | What is left |
|---|---|---|---|---|
| 1 | Move autonomously a set distance, stop accurately (PoC 1, Stage 1) | S1 straight cases 4/4 (S1 12/12, 2026-11-28) | PASS | A timed-run case is not tested. |
| 2 | Follow a path for 3 minutes with left and right turns (Stage 1) | S1 left-turn leg PASS; S8 endurance (3 min loop) | PARTIAL | S8 has no accepted result. Run S8 and fix what it finds. |
| 3 | Ramp and uneven surface, no manual help (PoC 2, Stage 3) | S1 ramp 12 deg and rough patch PASS; S10 sweep 5/10: 12-35 deg pass, 39/45/50 deg fail (wheels slip) | PARTIAL | Real ramp angle and tyre friction are unknown. Sim needs mu >= 0.81 at 39 deg. Torque is enough (1.5 N m per wheel at 39 deg vs 3.9 N m rated); grip is the limit. Measure on the real rover before changing code. |
| 4 | Underpass, tunnel, narrow bridge (Stage 3) | Tunnel and bridge PASS (S1); underpass FAIL (S10: stalls at the 39 deg up-ramp foot; geometry ASSUMED from "10 x 4 x 8 ft") | PARTIAL | The underpass fails on traction, the same as row 3. Get the real underpass ramp angle. |
| 5 | Detect a stationary obstacle, avoid it, resume the path (PoC 3, Stage 2) | S1 cones and barrels PASS; S11 cone in lane 1/3 with the lane cue (return error now < 0.05 m, but 2 of 3 overshoot the lane while dodging); 0/3 without the cue | PARTIAL | Fix the dodge-phase overshoot (lower clearance saturation, or release the gate when the cone is beside). A no-cue case needs a path-line cue. |
| 6 | Do not cross the arena boundary while detouring (Stage 2) | S7 boundary 2/3 (fence ASSUMED 16 x 3 m): cone on edge and mover crossing edge PASS, corner escape FAIL | PARTIAL | Rolling-grid A* for dead ends. Get the real fence layout. |
| 7 | Recognise stop, left, right, speed limit, traffic signal (PoC 4) | S2 camera 23/23 (2026-11-28, after the closed-gripper stow fix 6db845a) | PASS | Real camera not bought; colour thresholds and range are sim-tuned. |
| 8 | Do the matching action (stop, turn, slow, wait at red) (PoC 4) | S2b 9/9 in 4 of 4 runs (2026-11-28, 752c319-beaffec): stop 1.38-1.41 m before the sign, hold 2.74-2.87 s. Before the fixes: stop sign 2/5 | PASS | Fixed: (1) the S2b test parked the arm to the side in the camera view; the FSM's own stow then swung the red arm across the view and it read as a near stop sign (early halt); (2) a GREEN light seen past the sign ended the stop sign hold after 0.2-0.4 s. Rules now: stop sign = fixed 3 s hold, then drive on (LiDAR-clear arcs only); RED/AMBER = hold until a confirmed GREEN, safety limit 60 s (`signal_hold_max_s`). S9 not rerun with these changes. |
| 9 | Detect a parking zone, park inside it, stop (PoC 5) | S5 parking 6/6 (2026-11-28; also 6/6 on 2759706) | PASS | 4/6 with the flow speed source (vs 6/6 with encoders). |
| 10 | Grasp an object en route (Stage 3) | S4b vision grasp 4/4, S12 grasp from driving 6/6, S4 arm 5/7 | PASS (with caveats) | S4 fails 2/7 on stow height 0.615 m vs the 0.527 m PDF rule: kept as a written exception (team decision, option C). The sim grip-current check can say "secured" with an empty gripper. Payload size and the holding area are ASSUMED; no rim on the deck. |
| 11 | Smart decision zone: read QR/sign, choose the route (Stage 4) | S2c 7/7 | PASS | AR codes are not tested (S2c uses QR tags and signs; the camera pipeline decodes QR). |
| 12 | Dynamic obstacle: stop, wait, resume (Stage 5) | S3 8/10: all yield and avoid cases PASS; stress patrol at 0.4 and 0.8 m/s FAIL | PARTIAL | Real mover speed and behaviour at the venue are unknown. The patrol cases may not be solvable by waiting alone. |
| 13 | Safety: E-stop and 500 ms watchdog | S6 4/4 in simulation (simulated Mega bridge) | PASS (sim) | Mega firmware has the watchdog and E-stop latch but has **never run on a board**. Bench test is required. |
| 14 | Run without wheel encoders | `speed_source:=fused` (motor model) and `flow` (flow sensor + IMU Kalman). Flow: S1 12/12 (error mean 0.111 m), S5 4/6 | PARTIAL | Code default is still `encoders` (tests use it). Launch the real rover with `speed_source:=fused`. Motor gain, `icr_x`, battery divider: calibrate on the floor. Flow sensor not bought; driver not written. |
| 15 | Whole run end to end through the state machine | S9 full mission 2/2 on 2759706: COMPLETED at 510 s and 517 s (limit 539 s), 0 faults, 1 pedestal touch (0.01 m) per run | PASS (thin margin) | Only 22-29 s to spare. Remove the pedestal touch. Do not change the S9 MEAN_SPEED or the timeout formula. |
| 16 | Real hardware | None | GAP | See section 3. |

## 2. How to continue (in order)

Rule from the team: make every stage pass on its own first, then spend all effort on the full mission (S9).

1. **S9 rerun** (row 15) with the new traffic rules (beaffec), to confirm nothing broke.
2. **S8 endurance** (row 2): get a first accepted result.
3. **S11 overshoot** (row 5), then **S7 corner escape** with a rolling-grid A* (row 6).
4. **S3 stress patrol** (row 12), then a real lift check for the S4b grip (row 10).
5. **S9 margin** (row 15): more time margin, no pedestal touch.
6. Trigger-gated perception for signs, QR, VO and lane (deferred to the end by the team, to save Pi CPU).

## 3. Hardware bring-up (when parts arrive)

Nothing here is verified. Order:

1. **Buy parts** within the Rs 40,000 budget (RPi 5, LiDAR, BNO085 and the controller board are already owned). Re-do [BOM_FINAL.md](BOM_FINAL.md) with real prices: the motors and drivers are NOT owned.
2. **Mega bench test** (no motors first): pin map, 20 kHz PWM on Timer3/4, 500 ms watchdog, E-stop pin 30, servo motion, BNO085 on 5 V I2C (level shift if needed), battery divider ratio, grip-current scaling. Checklist: [esp32_protocol.md](esp32_protocol.md) section 4.4.
3. **Pi 5 headless run** with the real LiDAR, camera and Mega (no simulation on the Pi). Check topic rates with `ros2 topic hz`.
4. **Floor calibration**: wheel radius, motor speed constant (0.628 m/s at full duty is the no-load value), `icr_x`, ramp friction, chassis mass. Put the numbers in `src/igvc_description/config/robot_geometry.yaml` and rerun S1, S5 and the ramp case in simulation.
5. **Camera**: pixel-to-size calibration (gripper opening check), sign/QR ranges in real light.
6. **Arm**: real gripper opening, payload, holding area with a rim, stow height vs the real tunnel.
7. Then the stage tests on the real arena, in the same order as section 2.

## 4. Name mapping (competition stage to test suite)

Stage 1 basic navigation: S1 straight/turn, S8. Stage 2 obstacle avoidance: S1 cones/barrels, S11, S7. Stage 3 terrain and grasp: S1 ramp/bridge/tunnel/rough, S10, S4, S4b, S12.
Stage 4 decision zone: S2, S2b, S2c. Stage 5 dynamic obstacle: S3. Safety: S6. Whole mission: S9.

## 5. How the stages stack (cumulative behaviour)

Each stage adds to the stages before it. A rule added at one stage stays ON for every later stage. Some behaviours run only when their trigger occurs; then the rover goes back to path following with all the rules still ON. Source: `task_state_machine_node.py` (states) and `local_planner_node.py` (every planner cycle).

**A. Always ON (added in this order, never switched off later)**

| Layer | Added at | What it does | Where it runs |
|---|---|---|---|
| 0 Safety | always | E-stop latch, 500 ms `/cmd_vel` watchdog | Mega firmware / bridge |
| 1 Path following | Stage 1 | waypoint to waypoint, IMU = heading, wheels/model = distance | planner every cycle |
| 2 Static obstacles + boundary | Stage 2 | rollouts reject arcs that hit an obstacle or leave `boundary_polygon`; lane cue as a soft pull back to the lane centre | planner every cycle |
| 3 Terrain | Stage 3 | traction loss (`/slip_ratio`) -> TERRAIN_CROSSING with a speed cap, then back to NAVIGATE | state machine |
| 4 Traffic rules | PoC 4 | stop sign: stop, hold 3 s, go on. RED/AMBER: hold until a confirmed GREEN (limit 60 s). Speed-limit sign: cap until the next checkpoint. Arrow: turn (ignored during grasp and parking) | state machine, every NAVIGATE tick, before the waypoint check |
| 5 Dynamic obstacles | Stage 5 | a moving obstacle -> DYNAMIC_STOP (planner paused), wait until clear for 1.5 s, then go on. Also checked during the grasp FIND/APPROACH/SETTLE stages | state machine, every NAVIGATE tick |

**B. Conditional (only when the trigger occurs; then back to path following with layers 0-5 ON)**

| Trigger | Behaviour | Then |
|---|---|---|
| Payload seen: >= 3 detections in 1.5 s, range <= 1.5 m, AND the rover within 2.0 m (`grasp_station_radius_m`) of the Payload Station waypoint | stop, PAYLOAD_GRASP: one-shot pick, place on the holding area, stow (section 4.D of CLAUDE.md). Real failure -> open, stow, log `Payload NOT secured` | next waypoint |
| QR read before or at the Decision Zone | inject the LEFT or RIGHT branch waypoints | branch, then rejoin the course |
| No readable QR for 20 s at the Decision Zone | default RIGHT branch | same |
| Parking Bay reached | PARKING: align with the bay, stop inside | next waypoint (return home) |

**C. What is NOT done yet**

1. The payload trigger works only near the Payload Station (2.0 m). A red object elsewhere does not start a grasp. Team decision 2026-12-01: keep it so for now. Reason: the stop sign, the red light and the red arm also give red blobs. If the rulebook puts the object at an unknown place, the station gate must change to a shape/size check.
2. There is no test between the single stages and the full mission. S9 is the only test with all layers ON. The 30-environment S9 set (in progress) varies one layer per group (QR side, obstacle positions, sign type, payload position, start pose), so that each layer is used inside the full mission.
