# Handover: where the project stands (2026-11-27)

Written for whoever picks the repo up next. Read this first, then [CLAUDE.md](../CLAUDE.md) (hardware, topic contract, rules) and
[PLAN_NEXT_PHASE.md](PLAN_NEXT_PHASE.md) (phases). Every number below was measured in headless Gazebo against ground truth unless it says
"not verified". Nothing has been run on the real rover.

## 1. What this is

GUJCOST Robofest 6.0 IGVC autonomous rover. ROS 2 Jazzy, Ubuntu 24.04, Gazebo Harmonic. Target: Raspberry Pi 5 (no GPU, deployment only,
no simulation on it), one Arduino Mega 2560 for motors, servos and the BNO085, front 2D LiDAR (160 deg usable), one camera on the top plate.
Camera = soft path guidance. LiDAR = hard safety. IMU = the only heading source. No wheel encoders are assumed (see section 5).

## 2. How to run the tests

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
python3 tools/validation/validate_workspace.py        # must say ALL CHECKS PASSED
python3 -m pytest -q tests                             # 63 pass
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

| Stage | Suite | Result | Notes |
| :--- | :--- | :--- | :--- |
| S1 navigation | `s1_navigation.py` | **9/12 full run; every case passes alone** | Narrow bridge, ramp up/down and tunnel fail in sequence after the first teleport: planner memory carried across the test teleport (section 6). |
| S2b signs | `s2b_sign_actions.py` | 9/9 | Earlier in the session; not re-run after the latest planner changes. |
| S3 moving obstacle | `s3_dynamic.py` (10 cases) | **8/10 on the last full run (10/10 once, 8/10 twice)** | Head-on and the 0.4 m/s patrol fail late in a full run and pass alone, same carried-over-memory pattern. |
| S4 grasp (arm only) | `s4_grasp.py` | 5/7 | Both failures are the stow-height spec conflict (0.615 m vs 0.527 m); deferred. |
| S4b vision grasp | `s4b_vision_grasp.py` | **3/4** | "Starts 0.4 m from the payload" fails (section 6). |
| S5 parking | `s5_parking.py` | 4/6 | Reversed start and cone-in-way (60-66 deg off the bay axis). Not touched this session. |
| Not built yet | | | arena boundary, 3-minute endurance, return-to-line and cone-in-lane, underpass, grasp while driving, full mission, ramp sweep 12-50 deg |

## 4. What changed in the last session, and why

* **Moving obstacles** ([local_planner_node.py](../src/igvc_planning/igvc_planning/local_planner_node.py)). Crossing movers: stop, measure velocity
  (only while the rover stands still, because a 2D LiDAR centroid drifts with the viewpoint), wait, cross. New: if a measured mover will pass
  over the spot the rover stands on, the rover evades (time-indexed clearance, reverse arcs) instead of waiting. A direct closing-object probe
  on the scan catches a head-on mover that the cluster tracker splits into fragments. An unmeasured track that shows no velocity after 5 s is
  treated as static (wall edges), with a 15 s lockout. The arena's own mover plugin never moves (25 N thrust < 44 N friction), so the S3 test
  moves kinematic cylinders through `/world/igvc_arena/set_pose`.
* **Vision-guided grasp.** The old grasp state used fixed joint angles and never used the camera. The camera looked for a green payload while the
  arena payload is red. The "Payload Station" waypoint was the payload's own position, so the state was never entered (now an approach waypoint
  at (34.0, 0)). Now: `camera_node` publishes `/payload_target` (ground-plane ranging from the bottom edge of the colour blob, because the stowed
  arm hides the top of the payload); the state machine creeps to find it, backs off if closer than 0.5 m from the arm base, raises the arm to the
  pre-grasp pose through `/solve_ik`, creeps to 0.25 m, then calls `/arm/execute_pickup`. `/planner_pause` keeps the planner quiet meanwhile.
  The stowed gripper reaches about 0.30 m ahead of the arm base and pushes the payload off its pedestal if the rover gets that close with the arm folded.
* **Speed without encoders.** `speed_fusion.py`: motor model (command x battery voltage / 12 V, with lag), optional camera ground speed
  (`/vo_speed`), stand-still detection, pitch correction. In simulation the model alone is within 0.5 % on straights and 1.7 % on arcs. The camera
  term matches ground truth (1.00-1.02x) but does not help in the simulator, where the plant is the model by construction; it does fix the
  slick-floor case (19.6 % -> 0.9 %). Default `speed_source` is still `encoders` in the launch file. **On the real rover the Mega sends ticks = 0,
  so launch with `speed_source:=fused use_camera_speed:=false`.** Not verified on hardware: real motor gain, `icr_x` (pivot point 4 cm ahead of
  base_link), camera geometry, battery divider ratio.
* **Mega single link.** One USB serial to the Mega replaces both ESP32 boards. The frame layer is tested against the Python bridge
  (`tests/test_mega_firmware_protocol.py`). Firmware in `firmware/mega_controller/` builds (RAM 12 %, flash 7 %) but has **never run on a board**:
  pins are proposed, PWM frequency, watchdog, E-stop, servos, BNO085 on 5 V I2C and the battery divider need the bench.
* **Geometry.** `tests/test_geometry_consistency.py` fails if wheel radius (0.10 m, one changeable value), track (0.653 m) or the planner footprint
  (0.954 x 0.733 m) differ between URDF, params, firmware config, simulated bridge, slip detector and pose estimator.

## 5. Hardware and budget decisions

* [BOM_FINAL.md](BOM_FINAL.md): 4S LiFePO4 12.8 V 12 Ah (36 A continuous; a 6 Ah pack is too small for ramps), 30 A fuse, 12 AWG, 5.1 V 10 A buck for the Pi.
  Prices are estimates. It assumed the six motors and three BTS7960 drivers are already owned: **they are not**; the plan is 8 motors (3 with encoders,
  5 without), about Rs 1.6k each, which pushes the total near the Rs 40,000 limit. Re-do the totals with real prices.
* Ramp at 50 deg needs friction of at least 1.19; the simulator ground (mu 0.9) slips above about 42 deg. Treat 40 deg as the feasible ceiling until
  the tread is known. Torque margin at 50 deg is 1.25x only if the rover is 25 kg (the URDF says 14.7 kg: weigh the real chassis).
* Two encoders (one per side, middle wheels) would give real side speeds on the Mega's interrupt pins 2 and 3: about 40 kHz per channel at full speed,
  not verified on the board. The encoder and plain motors must have the same gearbox and rated speed.
* Payload size, colour and pedestal height are not in any rulebook text we have. The simulator assumes a red 7 cm x 12 cm cylinder on a 0.33 m
  pedestal; they are `payload_*` parameters in `camera_node`. Set them from the real payload.

## 6. Known problems (open)

1. **Planner memory is carried across a teleport.** In a full S1 run the narrow bridge, ramp and tunnel fail in sequence; each passes alone. Fix not done yet:
   when the pose jumps more than about 1.5 m, clear the LiDAR memory, dynamic tracks, closing-probe history, escape goal, progress reference and yield state.
   Bisect result (tunnel alone): the pre-session planner passes (47 s); the cause of the earlier tunnel failure was OUR planner additions, not the encoder-less
   changes: the closing-object probe and the evade mode reacted to tunnel wall fragments (measured speed about 0.1 m/s, short-lived tracks). Fixed by requiring a
   sustained track (n >= 10) and speed >= 0.2 m/s for evade, and an emptiness check on the probe's earlier position. Tunnel alone now passes (53 s).
2. **S3 full run 8/10** (see problem 1: re-check after the memory reset). "Two movers in sequence" is slow in a full run (waited 104.8 s, passed).
3. **S4b close start**: the payload is already off its pedestal before alignment begins. The real course starts the grasp from 1 m or more.
4. **Slip detector** threshold 0.35 never fires at 30 % slip (ratio is about 0.24 at 0.4 m/s). `dashboard_node.py` reads `msg.slip_ratio`; the field is `ratio`.
5. **`igvc_simulation` does not build**: a dangling symlink `build/igvc_simulation/worlds/_variant_s2c_branch_a_camera.sdf`. Remove the stale file and rebuild.
6. **Contract table** (CLAUDE.md / AGENTS.md): still missing `/cmd_vel_plant` (opt-in simulator plant relay, `IGVC_SIM_PLANT_RELAY=1`) and the `icr_x` change to the propagation law.
7. A simulation once froze (the clock stopped, the harness waited forever). Stop it by PID and run again on a fresh domain.

## 7. Next steps, in the order the plan gives

1. Resolve problem 1 (memory reset on a pose jump), then problem 2.
2. S5 parking (pre-align outside the pylons, creep on the bay axis at 0.15 m/s or less, stop at 0.08 m).
3. Arena boundary, 3-minute endurance, return-to-line and cone-in-lane, underpass (needs the clearance spec), grasp while driving, full mission.
4. One `robot_geometry.yaml` read by the URDF, estimator, planner and Mega config. Fix the `rover_params.yaml` key mismatch (`motor_serial_port` vs the node's `motor_port`).
5. A motor-calibration script for the real rover (straight-line timing at several speeds and voltages, step response for the lag, spin for the yaw gain).
6. When the board arrives: bench items in [esp32_protocol.md](esp32_protocol.md) section 4.4, then run on the Pi 5 headless (no simulation there).

## 8. Open decisions (need a person)

Wheel radius from the mech team (0.10 m now), payload and servo model (budget), underpass clearance, stow height (0.615 vs 0.527 m), whether to buy encoders,
and GPS (the README describes the arena as GPS-denied; we recommend not using GPS even if it is allowed: 2-5 m accuracy is useless in a 40 m arena).
