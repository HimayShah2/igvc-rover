# Robust Validation Suite (`tools/validation/robust/`)

Headless Gazebo Harmonic test harness and stage/contract suites for the GUJCOST Robofest 6.0 IGVC Rover.
Every suite measures **Gazebo ground truth** (`/world/igvc_arena/dynamic_pose/info`), spawns only processes
it tracks (`IGVC_ROBUST_TAG`), tears the simulator down on `SIGINT`/`SIGTERM`, and writes JSON results to
`results/` (`$ROBUST_RESULTS`).

---

## Files

| File | Scope | Autonomy Stack | Output JSON |
| :--- | :--- | :---: | :--- |
| [harness.py](harness.py) | `Sim` lifecycle, PID-tagged teardown, and Gazebo `GroundTruth` (`Pose_V` + `link_world()`). | — | — |
| [common.py](common.py) | `Rc` ROS client, `load_obstacles(igvc_arena.sdf)`, 2D convex `clearance()`, `teleport()`, `drive_to()`. | — | — |
| [s0_conformance.py](s0_conformance.py) | URDF static conformance (`--static-only`) + live LiDAR, camera frustum, stow, speed & turn checks. | Off | `s0_conformance.json` |
| [s1_navigation.py](s1_navigation.py) | 12-case autonomous navigation suite (straight/offset/reversed, left turn, cones+barrels, bridge, ramp, tunnel, rough/slick, parking). | On | `s1_navigation.json` |
| [s1b_lane.py](s1b_lane.py) | Camera lane-keeping (`lane_estimator` + `/lane_offset`) across color/contrast world variants with nominal & biased waypoints. | On | `s1b_lane.json` |
| [s1c_lane_course.py](s1c_lane_course.py) | Lane following on generated courses (`S1C_COURSE=mixed|sbend|uturn`) in 8 colour variants, carrot `S1C_LOOKAHEAD` m ahead pushed `S1C_BIASES` m sideways; `S1C_NOLANE=1` camera off, `S1C_DUMP=<prefix>` traces, `S1C_ORACLE=1` feeds the planner the TRUE lane offset (diagnostic). Env `IGVC_TEST_DOMAIN` / `IGVC_GZ_PARTITION` pick the ROS domain / Gazebo partition (all harness tests). | On (`lane_estimator_node`, `/lane_offset_v2`) | `s1c_lane_course_<course>_<on|off>.json` |
| [lane_framebank_course.py](lane_framebank_course.py) | Camera frames at ground-truth poses along a generated s1c course (curves included; `BANK_S_STEP`, `BANK_POSES=lat:yaw,...`) for offline estimator scoring with `lane_score.py`. | Off | `<out_dir>/bank.json` |
| [s2_camera.py](s2_camera.py) | Vision suite: left/right arrows, speed 30/50, STOP, QR `IGVC_CP_01`, traffic signal red/green/amber at `1–5 m` and `±30°`. | `camera_node` | `s2_camera.json` |
| [s6_estop_watchdog.py](s6_estop_watchdog.py) | Safety suite: `--strict-firmware`, 500 ms `/cmd_vel` watchdog brake, latched `/estop` override & clear recovery. | `pose_estimator_node` | `s6_estop_watchdog.json` |
| [s8_endurance.py](s8_endurance.py) | 3-minute (sim time) closed-loop path following (8x5 m loop south of the course, corners fed on ground-truth arrival 0.45 m). Pass: 180 s done, no stall > 15 s, clearance >= 0.07 m, roll < 25 deg, planner alive. Env `S8_LOGS`, `S8_DURATION_S` (trial only). | On | `s8_endurance.json` |
| [s9_mission.py](s9_mission.py) | Full mission through `task_state_machine_node` (started as an extra node, nothing teleported). Records the state sequence from the node log and `/target_waypoint` changes, per-leg times. Pass: COMPLETED within route/0.3 m/s + 120 s, no contact while moving, roll < 25 deg; SKIPPED only if the mission cannot start. Env `S9_LOGS`, `S9_TIMEOUT_S`, `S9_CONTACT_CLR`. | On + state machine | `s9_mission.json` |
| [loc_drift.py](loc_drift.py) | Localization drift vs Gazebo GT: straight 10 m, 90° turn, slow/fast, slick tile, and a position fix OFF vs ON (`0.5 m` gate; the test injects a `/checkpoint_correction` message, as the LiDAR landmark fix would. QR codes do not correct the pose). | `pose_estimator` + `checkpoint_correction` | `loc_drift.json` |
| [data_path.py](data_path.py) | E-stop and IMU data-path check: 50 Hz `/encoder_state` (ticks always 0: no wheel encoders; seq and E-stop only), 100 Hz IMU, noise, spin-sign conventions, E-stop latch. | Off (+ derived IMU check) | `data_path.json` |
| [s2b_sign_actions.py](s2b_sign_actions.py) | Closed-loop sign actions (STOP hold, speed signs, RED/AMBER wait for GREEN) with `camera_node` + `task_state_machine_node` + `local_planner_node`, judged on ground truth. | On | `s2b_sign_actions.json` |
| [s2c_decision_zone.py](s2c_decision_zone.py) | Decision zone: the QR / sign choice at `decision_signpost` and the branch the rover takes after `branch_divider`. | On | `s2c_decision_zone.json` |
| [s3_dynamic.py](s3_dynamic.py) | Moving obstacles (stop / wait / resume, no contact) on a bare-ground world with generated movers; the state machine is not in this stack. Crossing movers use the wait-and-dash of `crossing_wait.py`. | On (LiDAR, `dynamic_obstacle_node`, planner) | `s3_dynamic.json` |
| [s4_grasp.py](s4_grasp.py), [s4b_vision_grasp.py](s4b_vision_grasp.py), [s12_grasp_driving.py](s12_grasp_driving.py) | Arm suites (friction grasp, vision-guided grasp, grasp while driving). Need `arm_enabled:=true`: the PoC runs without the arm. | On + arm nodes | `s4_*.json`, `s4b_*.json`, `s12_*.json` |
| [comp_arm_carry.py](comp_arm_carry.py) | Arm carry on the competition map (2026-12-23): two objects picked at a station on leg 1 (fixed-pose waypoint grab), each placed in its own payload-area slot, then the rest of the competition route with the objects on the deck. Judged on ground truth (`objects.csv`) by `comp_bench.judge`. Needs `arm_enabled:=true`, `IGVC_ARM=1`, no bottom camera. Run `python3 comp_arm_carry.py OUT`, judge with `--judge OUT` (writes `verdict.txt`, reads `objects.csv`, `trace.csv`). | On + arm | `OUT/verdict.txt` |
| [s5_parking.py](s5_parking.py) | Precision parking in the 4-pylon bay at (42.0, -5.0). | On | `s5_parking.json` |
| [s7_boundary.py](s7_boundary.py) | Stays inside an ASSUMED 16 x 3 m fence (`boundary_polygon`). | On | `s7_boundary.json` |
| [s10_ramp_sweep.py](s10_ramp_sweep.py), [s11_lane_return.py](s11_lane_return.py) | Ramp-angle sweep and underpass; cone in the lane and return to the line. Generate their worlds under `/tmp/claude-1000/`. | On | under `ROBUST_RESULTS` |
| [s13_lidar_fix.py](s13_lidar_fix.py), [s14_curve_dynamic.py](s14_curve_dynamic.py) | LiDAR landmark position fix (`scan_match.py`); curved taped lane with movers, randomised by seed. | On | `s13_lidar_fix.json`, `s14_curve_dynamic.json` |
| [poc_bench.py](poc_bench.py) | The PoC acceptance: 6 benchmark maps (`tools/sim/poc_maps.py`, no payload zone, no arm) driven by the full-mission stack. `poc_bench.py 1 --headless`, `all`, `--judge DIR`. Takes the Gazebo lock `/tmp/claude-1000/gz.lock` itself. Status 2026-12-06 (owner report): map 1 passes, maps 2 to 6 do not all pass. | On + state machine | `<out>/mN/judge.txt`, `summary.txt` |
| [s9_envs.py](s9_envs.py), [s9_batch.py](s9_batch.py), [s9_failure_report.py](s9_failure_report.py) | 48 S9 environment variants (`e00`..`e47`; `--check` builds them without Gazebo), unattended batch with screenshots, failure report. `s9_envs.py` does not handle `--help`. | On + state machine | `<out>/eNN/` |
| [odo_fused.py](odo_fused.py), [vo_probe.py](vo_probe.py), [flow_calib.py](flow_calib.py) | Encoder-less speed checks: `/pose` and `/vo_speed` against ground truth; flow scale calibration (`real` mode needs only ROS). | partial | JSON / printed value |

---

## How to Run

Confirm zero leftover `gz sim` or `igvc_` processes first (`ps aux | grep -E "gz sim|igvc_"`). Two sims on the same `ROS_DOMAIN_ID` / `GZ_PARTITION` will contaminate each other.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash

# Static checks (no Gazebo)
python3 tools/validation/validate_workspace.py --strict-firmware
python3 tools/validation/robust/s0_conformance.py --static-only

# Individual live Gazebo suites (default ROS_DOMAIN_ID=43, GZ_PARTITION=robust_tests)
python3 tools/validation/robust/s0_conformance.py
python3 tools/validation/robust/data_path.py
python3 tools/validation/robust/loc_drift.py
python3 tools/validation/robust/s2_camera.py
python3 tools/validation/robust/s6_estop_watchdog.py
python3 tools/validation/robust/s1_navigation.py
```

### Environment Variables
- `ROBUST_RESULTS`: override output JSON directory (default: `tools/validation/robust/results`).
- `S1_TRACE=1`, `S1_LOGS`, `S2_LOGS`, `S6_LOGS`, `LOC_LOGS`, `DATAPATH_LOGS`: enable node logs / trajectory samples.
- `IGVC_TEST_DOMAIN` / `IGVC_GZ_PARTITION`: isolate `loc_drift.py`, `data_path.py`, `s2_camera.py`, or `s6_estop_watchdog.py` when another simulation is active on domain `43`.

## Grand finale maps

`finale_bench.py F1 F2 ...` drives and judges the maps of `tools/sim/finale_maps.py` and records a dataset. Layouts, weather, lighting, noise and commands: `docs/FINALE_MAPS.md`.
