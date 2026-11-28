# Robust Validation Suite (`tools/validation/robust/`)

Headless Gazebo Harmonic test harness and stage/contract suites for the GUJCOST Robofest 6.0 IGVC Rover.
Every suite measures **Gazebo ground truth** (`/world/igvc_arena/dynamic_pose/info`), spawns only processes
it tracks (`IGVC_ROBUST_TAG`), tears the simulator down on `SIGINT`/`SIGTERM`, and writes JSON results to
`results/` (`$ROBUST_RESULTS`).

---

## Files

| File | Scope | Autonomy Stack | Output JSON |
| :--- | :--- | :---: | :--- |
| [harness.py](file:///home/himayspc/igvc-rover-master/tools/validation/robust/harness.py) | `Sim` lifecycle, PID-tagged teardown, and Gazebo `GroundTruth` (`Pose_V` + `link_world()`). | — | — |
| [common.py](file:///home/himayspc/igvc-rover-master/tools/validation/robust/common.py) | `Rc` ROS client, `load_obstacles(igvc_arena.sdf)`, 2D convex `clearance()`, `teleport()`, `drive_to()`. | — | — |
| [probe_drive.py](file:///home/himayspc/igvc-rover-master/tools/validation/robust/probe_drive.py) | Raw physics probe: straight tracking and in-place spin scrub (`w = 0.5, 1.0, 1.5 rad/s`). | Off | — |
| [s0_conformance.py](file:///home/himayspc/igvc-rover-master/tools/validation/robust/s0_conformance.py) | URDF static conformance (`--static-only`) + live LiDAR, camera frustum, stow, speed & turn checks. | Off | `s0_conformance.json` |
| [s1_navigation.py](file:///home/himayspc/igvc-rover-master/tools/validation/robust/s1_navigation.py) | 12-case autonomous navigation suite (straight/offset/reversed, left turn, cones+barrels, bridge, ramp, tunnel, rough/slick, parking). | On | `s1_navigation.json` |
| [s1b_lane.py](file:///home/himayspc/igvc-rover-master/tools/validation/robust/s1b_lane.py) | Camera lane-keeping (`lane_estimator` + `/lane_offset`) across color/contrast world variants with nominal & biased waypoints. | On | `s1b_lane.json` |
| [s1c_lane_course.py](file:///home/himayspc/igvc-rover-master/tools/validation/robust/s1c_lane_course.py) | Lane following on generated courses (`S1C_COURSE=mixed|sbend|uturn`) in 8 colour variants, carrot `S1C_LOOKAHEAD` m ahead pushed `S1C_BIASES` m sideways; `S1C_NOLANE=1` camera off, `S1C_DUMP=<prefix>` traces, `S1C_ORACLE=1` feeds the planner the TRUE lane offset (diagnostic). Env `IGVC_TEST_DOMAIN` / `IGVC_GZ_PARTITION` pick the ROS domain / Gazebo partition (all harness tests). | On (`lane_estimator_node`, `/lane_offset_v2`) | `s1c_lane_course_<course>_<on|off>.json` |
| [lane_framebank_course.py](file:///home/himayspc/igvc-rover-master/tools/validation/robust/lane_framebank_course.py) | Camera frames at ground-truth poses along a generated s1c course (curves included; `BANK_S_STEP`, `BANK_POSES=lat:yaw,...`) for offline estimator scoring with `lane_score.py`. | Off | `<out_dir>/bank.json` |
| [s2_camera.py](file:///home/himayspc/igvc-rover-master/tools/validation/robust/s2_camera.py) | Vision suite: left/right arrows, speed 30/50, STOP, QR `IGVC_CP_01`, traffic signal red/green/amber at `1–5 m` and `±30°`. | `camera_node` | `s2_camera.json` |
| [s6_estop_watchdog.py](file:///home/himayspc/igvc-rover-master/tools/validation/robust/s6_estop_watchdog.py) | Safety suite: `--strict-firmware`, 500 ms `/cmd_vel` watchdog brake, latched `/estop` override & clear recovery. | `pose_estimator_node` | `s6_estop_watchdog.json` |
| [s8_endurance.py](file:///home/himayspc/igvc-rover-master/tools/validation/robust/s8_endurance.py) | 3-minute (sim time) closed-loop path following (8x5 m loop south of the course, corners fed on ground-truth arrival 0.45 m). Pass: 180 s done, no stall > 15 s, clearance >= 0.07 m, roll < 25 deg, planner alive. Env `S8_LOGS`, `S8_DURATION_S` (trial only). | On | `s8_endurance.json` |
| [s9_mission.py](file:///home/himayspc/igvc-rover-master/tools/validation/robust/s9_mission.py) | Full mission through `task_state_machine_node` (started as an extra node, nothing teleported). Records the state sequence from the node log and `/target_waypoint` changes, per-leg times. Pass: COMPLETED within route/0.3 m/s + 120 s, no contact while moving, roll < 25 deg; SKIPPED only if the mission cannot start. Env `S9_LOGS`, `S9_TIMEOUT_S`, `S9_CONTACT_CLR`. | On + state machine | `s9_mission.json` |
| [loc_drift.py](file:///home/himayspc/igvc-rover-master/tools/validation/robust/loc_drift.py) | Localization drift vs Gazebo GT: straight 10 m, 90° turn, slow/fast, slick tile, and checkpoint correction OFF vs ON (`0.5 m` gate). | `pose_estimator` + `checkpoint_correction` | `loc_drift.json` |
| [data_path.py](file:///home/himayspc/igvc-rover-master/tools/validation/robust/data_path.py) | Encoder/IMU contract check: 50/100 Hz rates, `39,524 CPR` quantization, noise, F/R/L/R sign conventions, E-stop freeze. | Off (+ derived IMU check) | `data_path.json` |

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
