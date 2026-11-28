# Handover: where the project stands (2026-11-28)

Written for whoever picks the repo up next. Read this first, then [CLAUDE.md](../CLAUDE.md) (hardware, topic contract, rules) and
[PLAN_NEXT_PHASE.md](PLAN_NEXT_PHASE.md) (phases), [COMPETITION_COVERAGE.md](COMPETITION_COVERAGE.md) (status per competition task, what is left,
hardware bring-up order) and [DECISIONS.md](DECISIONS.md) (decision log and the team's working preferences). Every number below was measured in headless Gazebo against ground truth unless it says
"not verified" or "pending". Nothing has been run on the real rover.

## 1. What this is

GUJCOST Robofest 6.0 IGVC autonomous rover. ROS 2 Jazzy, Ubuntu 24.04, Gazebo Harmonic. Target: Raspberry Pi 5 (no GPU, deployment only,
no simulation on it), one Arduino Mega 2560 for motors, servos and the BNO085, front 2D LiDAR (160 deg usable), one camera on the top plate.
Camera = soft path guidance. LiDAR = hard safety. IMU = the only heading source. No wheel encoders are assumed (see section 5).

## 2. How to run the tests

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
python3 tools/validation/validate_workspace.py        # must say ALL CHECKS PASSED
python3 -m pytest -q tests                             # 180 passed on 2026-11-28 (after commit 2759706)
# Gazebo suites (headless). Pick a private ROS domain and Gazebo partition so runs do not collide:
export IGVC_TEST_DOMAIN=46 IGVC_GZ_PARTITION=my_run
python3 -u tools/validation/robust/s1_navigation.py            # argv = substrings of case names
python3 -u tools/validation/robust/s3_dynamic.py
python3 -u tools/validation/robust/s4b_vision_grasp.py
```

Notes: `S1_LOGS`, `S3_LOGS`, `S4B_LOGS` = a directory for per-node logs; `ROBUST_RESULTS` = where JSON goes. Run ONE suite at a time per machine:
three simulations at once starve the CPU and cause false failures. Never `pkill -f` or `killall`: kill only the PIDs you started.
The harness tears the simulator down on SIGINT. See [tools/validation/robust/README.md](../tools/validation/robust/README.md).

## 3. Status by stage

Source: the stage tracker of 2026-11-28. "Last result" is the newest measured result. Rows marked pending have no result yet.

| Stage | Suite | Last result | Notes |
| :--- | :--- | :--- | :--- |
| S1 navigation | `s1_navigation.py` | **12/12** (2026-11-28, rerun after later changes) | Earlier 9/12 in a full run was the planner memory carried across a teleport (section 6, item 1). |
| S2 camera recognition | `s2_camera.py` | **23/23** (2026-11-28, after 6db845a) | Regression to 19/23 at 4e6e588 was caused by the sim finger sign fix: open fingers swung into the camera view. The gripper now stows closed. |
| S2b sign actions | `s2b_sign_actions.py` | stop_sign 2/5 on 2759706 (2026-11-28); the other 8 cases pass in all 5 runs | stop_sign FAIL (intermittent). Passes: 1.42 m and 1.41 m before the sign (FSM halt at detected 0.89 m). Fails: 1.84 m before the sign (limit 1.55 m, no logs); twice no stop between x 22 and 24 m although the FSM logged the halt at 'detected 0.88 m' and '0.65 m' (the 0.65 m halt came 1.8 s after the start at x 20.5, so about 3 m before the sign). Probable cause (not confirmed): wrong sign range estimate, rover stops too early. Logs: /tmp/claude-1000/pay9/s2bx/r{1,2,3}/logs. |
| S2c decision zone | - | 7/7 (HEAD 4e6e588; again on 2759706 before the cap change) | |
| S3 moving obstacle | `s3_dynamic.py` (10 cases) | **8/10** (2026-11-28 09:38) | All yield and avoid cases pass. Stress patrol at 0.4 m/s and at 0.8 m/s fail. |
| S4 grasp (arm only) | `s4_grasp.py` | 5/7 | Stow height 0.615 m vs the 0.527 m spec: no pose meets all limits. User decision 2026-11-28: keep 0.615 m (arena openings 1.22 m wide, tunnel 1.52 m high). The 0.527 m PDF rule stays a written exception. |
| S4b vision grasp | `s4b_vision_grasp.py` | **4/4** (commit cb34d07 orchestrator rerun; 4/4 on c9a0dae) | One-shot pick, carry to the deck holding area, release, stow. Open: the "starts close" case reports lifted=False but still passes with outcome secured. The sim grip-current check can say secured with an empty gripper. |
| S4b gripper sim test | `IGVC_SIM_GRIPPER_OPENING_M=0.05` | 0/4 (commit aaa28b6) | All cases fell back to the fixed pose; the camera rejected a 0.054 m blob on the opening check. Check off: 3/4. Real opening is for the owner to measure. |
| S5 parking | `s5_parking.py` | **6/6** (2026-11-28, stall detour commit; also 6/6 on 2759706) | One live run only after the change. |
| S7 boundary | `s7_boundary.py` | 2/3 (ASSUMED fence x -1..15, y -1.5..1.5) | Cone on edge line and mover crossing the edge pass. Corner escape fails: the rover stays in the pocket. Needs a rolling-grid A*. |
| S8 endurance | - | no accepted result | Open. |
| S9 full mission | `s9_mission.py` | **2/2 PASS** (2026-11-28, on 2759706, real 539 s limit) | Run 1: COMPLETED at 510 s; run 2: COMPLETED at 517 s. Faults 0, 1 contact each (clr 0.01 m, payload_pedestal), pose error max 0.39 / 0.36 m, end 0.21 / 0.08 m. Payload secured (sim grip check, see open problems), sign cap cleared at the checkpoint, parking and return leg CP7a-CP7b-CP0 done. Time margin is small (22-29 s). |
| S10 ramp sweep + underpass | - | 5/10 (rerun 2026-11-28, same result) | Ramps 12-35 deg pass. 39, 45 and 50 deg fail (wheels spin, no climb). Underpass at 39 deg fails at the up-ramp foot. The real slope and tread friction are unknown. |
| S11 cone in lane | - | 1/3 with the lane cue on (4e6e588); 0/3 without (90f4b14) | Lane end cost cut the lateral error to 0.016 / 0.001 / 0.044 m. The excursion check still fails 2 of 3 (dodge-phase overshoot). |
| S12 grasp from driving | - | **6/6** (commit c9a0dae rerun; 6/6 on 151dbc6) | All fire before the reach at 1.44-1.45 m, lift, place on the holding area, reset. Min clearance 0.010 m. |
| Stall guard | | committed 56a4fe7, default OFF | Inactive in sim. Needs `/vo_speed` or `/slip_ratio` live in the sim launch. |
| Flow + IMU speed | | committed a26a8d4, opt-in (`speed_source:=flow`) | S1 12/12 with flow. Estimate error mean 0.111 m, max 0.208 m (encoders: 0.026 / 0.091 m). S5 4/6 with flow (before the 2026-11-28 S5 6/6). Default stays `encoders`. |
| Payload tracking | | committed 33e40b1 | Idle about 0.06-0.10 ms per frame; armed about 0.9-1.3 ms per frame. |

Rules: one Gazebo suite at a time (flock `/tmp/claude-1000/gz.lock`), commit only after tests pass, real numbers only.

Arena sizes (user, 2026-11-28, approximate): underpass 10 x 4 x 8 ft (L x B x depth, ramp down under a surface), narrow passage 10 x 4 ft,
tunnel 15 x 4 x 5 ft (L x B x H). Rover 0.954 x 0.733 m, so 0.24 m is free on each side in 1.22 m.

## 4. What changed, and why (2026-11-27 to 2026-11-28)

* **S9 mission waypoints** (2759706, c9a0dae, 100ef82, e9e4d5d). Tunnel Entry CP3e is (23.7, -2.6), entered head-on. Parking Approach CP6a is (39.8, -5.0), entered head-on. Return-leg waypoints CP7a (31.0, -0.8) north of the tunnel and CP7b (15.0, 0.2) north of crate_1. A straight 0.6 m back-off runs after the grasp. Mover velocity is not learned and unmeasured tracks do not yield while the rover is pitched or rocking.
* **SPEED_LIMIT sign cap** (2759706). The cap now ends when the next waypoint is reached (user decision "until next checkpoint"). Before, the 0.30 m/s cap stayed on to the end of the mission and made the return leg too slow. With it, S9 passed 2/2 (section 3).
* **One-shot payload pick** (cb34d07, 151dbc6). The old grasp creeped to the payload and called `/arm/execute_pickup` in stages. Now the rover waits for a confirmed `/payload_target`, then runs one pick, carry, release and stow. S12 uses an early trigger: an IDLE payload check at half scale with the arm mask, trigger range 1.5 m.
* **Camera payload tracking** (33e40b1). The state machine halts at the standoff when `/payload_target` is confirmed. The camera runs an IDLE check (1 frame in 5) and an ARMED check at full resolution.
* **Arm stow with the gripper closed** (6db845a). Open fingers swing into the camera view. The sim finger sign was the cause of the S2 regression.
* **Lane end cost** (4e6e588). Once nothing is within 1.5 m ahead, each arc pays a cost for the lane offset and the heading error at its end, so the rover returns to the lane centre after passing a cone.
* **Planner** (268bce8, 064671e). A stall detour leans 1.3 rad to the freer side for at most 14 s, instead of a random escape. The pose-jump reset clears the planner state on a jump.
* **Boundary polygon** (92b4dbd). A rollout that comes within 0.10 m of the fence edge is cut. S7 tests it.
* **Speed without encoders** (a26a8d4, 56a4fe7). `speed_fusion.py` is the motor model plus optional camera ground speed. `speed_source:=flow` is opt-in. On the real rover the Mega sends ticks = 0, so launch with `speed_source:=fused use_camera_speed:=false`. Not verified on hardware: real motor gain, `icr_x` (pivot point 4 cm ahead of base_link), camera geometry, battery divider ratio.
* **Mega single link.** One USB serial to the Mega replaces both ESP32 boards. Firmware in `firmware/mega_controller/` builds (RAM 12 %, flash 7 %) but has **never run on a board**. Pins, PWM frequency, watchdog, E-stop, servos, BNO085 on 5 V I2C and the battery divider need the bench.
* **Contract and geometry** (73667b6, fcb1ad4). One `robot_geometry.yaml` is read by the URDF, the nodes and the firmware header. The contract docs now include `/cmd_vel_plant` (opt-in, `IGVC_SIM_PLANT_RELAY=1`), `0x03` (battery voltage) and `0x12` (soft E-stop). The Mega firmware latches E-stop on an open pin or a `0x12` frame.
* **Geometry tests.** `tests/test_geometry_consistency.py` fails if wheel radius (0.10 m), track (0.653 m) or the planner footprint (0.954 x 0.733 m) differ between files.
* **Moving obstacles and sign actions** (2026-11-27 commits). Crossing movers: stop, measure velocity while standing still, wait, cross. If a measured mover will pass over the rover's spot, the rover evades. Arrow signs were parsed as branch tags and never ran; fixed.

## 5. Hardware and budget decisions

* [BOM_FINAL.md](BOM_FINAL.md): 4S LiFePO4 12.8 V 12 Ah (36 A continuous; a 6 Ah pack is too small for ramps), 30 A fuse, 12 AWG, 5.1 V 10 A buck for the Pi.
  Prices are estimates. It assumed the six motors and three BTS7960 drivers are already owned: **they are not**; the plan is 8 motors (3 with encoders,
  5 without), about Rs 1.6k each, which pushes the total near the Rs 40,000 limit. Re-do the totals with real prices.
* Ramp at 50 deg needs friction of at least 1.19; the simulator ground (mu 0.9) slips above about 42 deg. Treat 40 deg as the feasible ceiling until
  the tread is known. Torque check: the URDF mass is about 14.7 kg (1.5 N*m per wheel at 39 deg), so torque is enough and grip is the limit (mu >= tan 39 deg = 0.81). Weigh the real chassis and measure wheel-on-ramp mu.
* Stow height 0.615 m (above the PDF overall height 0.527 m) is kept for the sim by user decision (2026-11-28). The real rover must confirm the arena tunnel clearance.
* Two encoders (one per side, middle wheels) would give real side speeds on the Mega's interrupt pins 2 and 3: about 40 kHz per channel at full speed,
  not verified on the board. The encoder and plain motors must have the same gearbox and rated speed.
* Payload size, colour and pedestal height are not in any rulebook text we have. The simulator assumes a red 7 cm x 12 cm cylinder on a 0.33 m
  pedestal; they are `payload_*` parameters in `camera_node`. Set them from the real payload. Gripper width bias: the camera reads a 7 cm item as 5.4-6.4 cm. Not fixed in sim; pixel-to-size calibration is to be redone on the real rover.
* Optical-flow option under evaluation: MicoAir MTF-02P optical flow + ToF sensor as an encoder replacement (feeds `/vo_speed`). Its UART driver is not written; it needs the datasheet.

## 6. Known problems (open)

1. **Planner memory across a teleport.** Fixed by the pose-jump reset (064671e). S1 12/12 on the 2026-11-28 rerun. Re-check the S3 full run after this change.
2. **S3 stress patrol** (0.4 m/s: faults 142, rammed 450, clearance 0.01 m; 0.8 m/s: faults 450, rammed 1469, clearance 0.00 m) fails. The head-on and 0.4 m/s cases pass alone.
3. **S4b grip check.** The "starts close" case passes with outcome secured while lifted=False. The sim grip-current check passes with an empty gripper. Needs a real lift check or a gripper-width check.
4. **S9 time margin.** Both full runs pass, but with only 22-29 s to spare of 539 s. The rover also touches the payload pedestal once per run (clr 0.01 m).
5. **Slip detector.** The threshold was set to 0.25 in 73667b6. The 30 % slip case has not been re-measured. `dashboard_node.py` reads `msg.slip_ratio`; the field is `ratio`. Not checked in this update.
6. **`igvc_simulation` build.** A dangling symlink in `build/igvc_simulation/worlds/` was reported. Not checked in this update: remove the stale file and rebuild.
7. **S7 corner escape** fails (stuck in the pocket, never leaves the fence). Needs a rolling-grid A*. The real fence is not known.
8. **S10 ramp sweep**: 39 deg and above fail. Real slope and tread friction are unknown.
9. **S11 excursion** (dodge phase overshoot). Next: lower the clearance saturation (0.8), or release the gate once the cone is beside. A cue-off case needs a path-line cue.
10. **A simulation once froze** (clock stopped, the harness waited). Stop it by PID and run again on a fresh domain.

## 7. Next steps, in order

1. S2b stop_sign passes 2 of 5 runs on 2759706; the fails stop too early (logged range 0.65-0.88 m while the rover was up to ~3 m from the sign). Make S2b record the ground-truth pose at the FSM halt, compare it with the logged range, then fix the range estimate in camera_node.
2. Increase the S9 time margin and remove the payload-pedestal contact. Do not change the S9 MEAN_SPEED or timeout formula.
3. S8 endurance: first accepted result.
4. S11 excursion, then S7 corner escape (rolling-grid A*).
5. S3 stress patrol (0.4 and 0.8 m/s), then the S4b grip check.
6. S10: measure real ramp friction and weight before changing the ramp limits.
7. When the board arrives: bench items in [esp32_protocol.md](esp32_protocol.md) section 4.4, then run on the Pi 5 headless (no simulation there). Include the Mega firmware (never run on a board).

## 8. Open decisions (need a person)

Wheel radius from the mech team (0.10 m now), payload and servo model (budget), underpass clearance, whether to buy encoders, the real payload size and station height,
the real fence layout (S7 uses an assumed 16 x 3 m rectangle), the gripper opening (S4b check), and GPS (the README describes the arena as GPS-denied; we recommend not using GPS even if it is allowed: 2-5 m accuracy is useless in a 40 m arena).
