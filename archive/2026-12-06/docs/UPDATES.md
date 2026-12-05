# UPDATES — Robot, World and Test Re-baseline (2026-11-26)

This file records every change made to bring the simulated rover and arena in line with the
two source documents (competition guideline `document.pdf`, team report `robofest6igvc.pdf`) and
the project guide (`docs/COMPLETE_SYSTEM_GUIDE.md`). Each row says what changed, why, and where
the source documents disagree so the team can resolve it. Verification results are in section 6.

Legend: **[DOC]** value taken from a document. **[ASSUMED]** the documents do not say; value is my
engineering choice and must be confirmed. **[CONFLICT]** documents disagree; choice noted.

---

## 1. Robot model (`src/igvc_description/urdf/rover.urdf.xacro`)

| Item | Before | After | Basis |
|---|---|---|---|
| Track width | 0.58 m (overall width 0.66 m) | **0.653 m** (overall **0.733 m**) | [DOC] PDF p.3 overall 95.4 x 73.3 x 52.7 cm |
| Wheel radius | 0.10 m | 0.10 m (unchanged) | [CONFLICT] guide 0.08 m, hardware doc 0.10 m (20 cm dia), PDF 22.5/25 mm |
| Chassis mass | 22 kg | **8 kg** (box inertia recomputed) | [DOC] PDF p.58 design target 15 kg total |
| Wheel mass | 1.5 kg each | **0.9 kg** each | as above |
| LiDAR | top of chassis, x=0.28, z=0.43, 360 deg | **lower plate, lateral centre, x=0.425 (5 cm past front face), z=0.15, +-80 deg (160 samples)** | [ASSUMED] owner description. The front wheels reach x=0.477 and rise above the scan plane, so they block everything beyond +-80 deg (a first +-100 deg setting measured 36 blocked returns) |
| Camera | x=0.395, z=0.30 (inside chassis box height) | **top plate, front centre: x=0.325, z=0.40**, pitch 0.08 rad down | owner description |
| Arm joint zero | joint angle measured from vertical | **zero = arm pointing forward (horizontal); positive = up** | matches `arm_ik_solver_node` (bug fix, see 1.1) |
| Shoulder height h0 | 0.08 m | **0.12 m** above arm base | [DOC] guide 8.1 |
| Upper arm / forearm / wrist-to-grasp | 0.12 / 0.15 / ~0.16 m | **0.15 / 0.14 / 0.08 m** | [DOC] guide 8.1 |
| Joint limits j1..j4 | +-1.57, +-1.57, +-2.0, +-1.57 | **+-1.57, [-0.78, 1.57], [-2.09, 0.52], +-1.57** | `rover_params.yaml` values |
| Joint effort | 2.0 N*m | **1.1 N*m** | [DOC] MG996R 11 kgf-cm = 1.08 N*m at 6 V |
| Arm link masses | 0.25-0.4 kg | 0.06-0.12 kg (servo-class) | MG996R is 55 g |
| Gripper palm / finger base | palm 0.10 m, fingers at z=0.09 | palm 0.05 m, fingers at z=0.045 | puts the grasp centre 0.08 m from the wrist |

### 1.1 Bug found: arm angle convention
`arm_ik_solver_node.py` computes shoulder/elbow angles **up from horizontal**; the URDF measured
them **from vertical**, and the code's "stowed upright" posture `[0, 1.48, -0.2, 0]` therefore
pointed the arm **forward and horizontal**, over the camera. Stage 6 still passed because it only
checked that two joints moved more than 0.05 rad. Fixed by giving `arm_joint_2` a +pi/2 origin
rotation and negating the pitch axes of joints 2-4.

### 1.2 Open items (not decidable from the documents)
* **Stow height.** The guide's stow pose `(0, 75 deg, -110 deg, 35 deg)` puts the arm top at
  **0.615 m**, above the PDF overall height of **0.527 m**. Either the stow pose or the arm base
  height must change. Flagged, not silently changed.
* **Wheel radius** (three values above). Speed, odometry and encoder maths all depend on it.
* **Payload** mass and size are not in any document. Assumed 0.15 kg, 7 cm x 12 cm cylinder
  (a 0.3 kg payload exceeds what one MG996R shoulder can hold at extension).
* **Servos:** PDF says 5x MG996R; hardware doc says 2x DS3218 (shoulder, elbow) + 3x MG996R.
  Simulated with MG996R-class torque (the weaker case).

## 2. Software parameters

| File | Change | Reason |
|---|---|---|
| `igvc_planning/local_planner_node.py` | `track_width` 0.58 -> 0.653; `max_v` 0.8 -> **0.6 m/s**; clearance half-width 0.33 -> **0.40 m** | 60 RPM x r 0.10 m = 0.628 m/s is the motor ceiling; rover is now 0.733 m wide |
| `igvc_planning/local_planner_node.py`, `igvc_perception/dynamic_obstacle_node.py` | LiDAR-to-base offset 0.28 -> **0.425 m** | LiDAR moved |
| `igvc_simulation/simulated_esp32_bridge.py` | `track_width` 0.58 -> 0.653 | consistency |
| `igvc_control/arm_ik_solver_node.py` | links 0.15 / 0.14 / 0.08, h0 0.12 | guide 8.1 |
| `igvc_control/arm_manipulator_node.py` | **rewritten sequence**: calls `/solve_ik` for the guide waypoints (pre-grasp (0.25,0,0.15), grasp z=0.04, lift z=0.22), checks joint limits, stows with `(0,75,-110,35) deg` | the old sequence replayed fixed postures and never used the payload position |
| `igvc_bringup/config/rover_params.yaml` | wheel separation 0.653; arm links `[0.12,0.15,0.14,0.08]`; LiDAR sector +-80 deg | consistency with URDF |

## 3. World (`src/igvc_simulation/worlds/igvc_arena.sdf`)

| Item | Before | After |
|---|---|---|
| Tunnel | 4.0 m long, 1.45 m clear height, wrong unit comments | **4.6 m long (x 24.2-28.8), 1.22 m clear width, 1.55 m clear height** (spec 4.57 x 1.22 x 1.52 m) |
| Underpass (10 x 4 x 8 ft) | absent | **added** at (47, 0): 3.05 x 1.4 m slab, 0.80 m clear height [ASSUMED]; the 8 ft "depth" is undefined in the PDF |
| Turn signs | absent | **left / right arrow signs** at (44, 2) and (46, 2) |
| Checkpoint 1 | absent | **post at (5.0, 1.0)**, tag `IGVC_CP_01` (map reset position (5,0)) |
| Dynamic obstacle | patrol end inside bridge deck | end moved to y=-1.4 (curb outer edge -1.90) |
| Payload | 0.18 m radius pedestal, 0.3 kg | **0.05 m post**, object centre z=0.39 (guide grasp z=0.04 above arm base), **0.15 kg** |
| Parking pylons | visual only | **collision added** so contact is physically detectable |
| Friction | unset on ramps/bridge | 0.7 on ramps and bridge; **new low-friction tile zone (mu 0.3)** at (31.5,-5); **new uneven patch** (56 bumps, 1-4 cm) at (31.5,-1.9) |
| Physics name | `1ms` (step is 2 ms) | `2ms` |

Corrections to the automated world review: the checkpoint map's x/y are the **rover position**
at scan time, not the post position, so the 0.6-1.0 m post offsets are intentional.

Still open: traffic-signal lenses are static (no state machine), texture paths are absolute
(`file:///home/himayspc/...`, world not portable), grand-arena "no guiding line" vs. taped PoC
course are in the same world file.

## 4. New textures
`sign_arrow_left.png`, `sign_arrow_right.png` (blue board, white arrow; the camera node already
detects `ARROW_LEFT` / `ARROW_RIGHT`).

## 5. New tests
See `tools/validation/robust/README.md` once present (harness, S0 conformance, per-stage suites).
Tests measure **ground truth from Gazebo** (`/world/igvc_arena/dynamic_pose/info`), never the
nodes' own estimates, and write JSON results.

## 6. Verification record
Filled in below as each suite is run. Anything not listed here has **not** been run.

### 6.1 Static + unit checks (run 2026-11-26)
* `python3 tools/validation/robust/s0_conformance.py --static-only`: 13/13 pass (mass 14.7 kg, 0.733 x 0.954 m, arm 0.12/0.15/0.14 m, joint limits, IK defaults = URDF, planner `max_v` 0.6 <= 0.628 m/s).
* `pytest tests/` (delegated work): 22 passed. `tools/validation/validate_workspace.py`: all checks passed.

### 6.2 S0 live conformance in headless Gazebo (autonomy stack OFF for raw-drive checks)
Result: **21 pass, 2 warn, 1 FAIL of 24** (`tools/validation/robust/s0_conformance.py`).
* PASS: LiDAR 160 deg centred, 0.15-12 m, **0 returns from the rover's own body**; stow posture held to 0.013 rad by 1.1 N*m servos;
  stowed arm is outside the camera frustum (nearest link 10 cm ahead of and 13 cm above the lens); speed tracking 0.48 m/s at 0.5 commanded;
  over-speed command limited (1.5 m/s command -> 0.58 m/s); straight-line heading drift 0.0 deg.
* WARN: wheel radius (three conflicting values); stowed height 0.645 m measured vs 0.527 m PDF overall height.
* **FIXED (was FAIL): in-place turning.** Two root causes, found by logging wheel speed vs body yaw (wheels spun at the commanded rate while the body did not yaw):
  1. The `DetachableJoint` plugin in the URDF **welds the gripper to `payload_object` at world start** (log: "Creating detachable joint"), tethering the rover to a body 35 m away. This also silently affected the old 9-stage suite. The plugin is **removed**; the grasp must now hold by finger friction (tested in the grasp suite).
  2. Anisotropic wheel friction (mu 1.2 / mu2 0.3): DART applies mu/mu2 along a world-fixed direction (URDF `fdir1` is dropped by the converter), which pinned yaw near multiples of 90 deg. Wheels are now isotropic mu 0.8.
  After both fixes: commanded 0.5 / 1.0 / 1.5 rad/s gives 0.33 / 0.66 / 0.97 rad/s (about 65 %, normal skid-steer scrub), centre drift 0.04-0.09 m. Straight 0.5 m/s gives 0.482 m/s with 0.00 deg heading drift.

### 6.3 Test-process notes
* An earlier "9/9 on the new mount" run was discarded: a gz server from the previous run was still alive and could have fed it old geometry.
* The first S0 live run reported "speed tracking" and "over-speed limited" as measured at ~0.02 m/s: the planner was running and publishing
  zero velocity. Those results were invalid and the checks now run with the stack off.
* Gazebo's pose stream reports link poses relative to the parent model; `Sim.gt.link_world()` converts them. An earlier occlusion check that
  ignored this was wrong.

### 6.4 Not yet run
Stage-by-stage robust suites (S1-S7 cases), localization / encoder / IMU data-path checks, the arm pick (payload lift) test, and a full
re-run of the old 9-stage verifier on the new geometry and world. The old verifier's pass for stage 6 is **not** evidence of a working grasp.

---

## 7. Navigation re-design: APF replaced by a rollout planner (2026-11-26)

**Why.** Cone avoidance on the straight leg (`cone_1` at 3.2, -0.35) was unreliable: the rover touched the cone, stalled or took 1.7 m detours.
Causes: APF forces ignore the 0.954 x 0.733 m footprint and the speed limits, hysteresis/stall patches fight each other, and the 160 deg LiDAR (0.425 m ahead of base_link) forgets obstacles once they are beside the body.
Common practice (Nav2 DWB/MPPI, VFH) keeps a persistent obstacle map and scores candidate arcs; APF is known for local minima and oscillation.

**What changed** (`src/igvc_planning/igvc_planning/local_planner_node.py`, rewritten; old file kept in the session scratchpad only):
* World-frame obstacle memory (30 s, entries cleared only where the LiDAR can see and reports nothing).
* 3 s constant-(v, w) rollouts, 7 speeds x 21 turn rates (+ slow reverse when nothing is admissible), numpy-vectorised (~4 ms/cycle).
* Hard constraints: swept rectangular footprint must keep 0.07 m from every obstacle; the arc must be stoppable at 0.8 m/s^2.
* Score: goal progress, end heading, clearance, speed, steering smoothness; truncated arcs penalised.
* Stall detector (<0.15 m progress in 6 s) injects a temporary escape waypoint. Topic contract unchanged (`/pose`, `/target_waypoint`, `/obstacle_list`, `/lane_offset` in; `/cmd_vel` out; now 10 Hz). `CLAUDE.md` / `AGENTS.md` section 4C and the README notes updated.

**Verified so far.** Offline arc tests (clear, cone ahead, goal behind, tunnel walls) and a kinematic closed loop pass the cone with 0.15 m clearance.
In Gazebo (S1 "straight" cases) the rover no longer touches `cone_1` (clearance 0.15 m and 0.32 m, previously 0.09-0.10 m) but **does not yet reach the goal in 90 s** (final error 1.24 m and 1.47 m). Cause not yet found; weights are untuned. The full 12-case S1 run has **not** passed.
* **Subsequent planner & lane updates**:
  * Added **raw point memory** (persisting raw LiDAR scan endpoints in the world-frame obstacle memory) and the **`traversable_zones`** parameter on `local_planner_node` (e.g. `[17.3,-3.2,23.8,-1.8]` for ramp/bridge corridors).
  * Gated [checkpoint_correction_node.py](file:///home/himayspc/igvc-rover-master/src/igvc_localization/igvc_localization/checkpoint_correction_node.py) resets to `max_gate_m = 0.5 m` (rejecting distant false resets).
  * Ran [s1b_lane.py](file:///home/himayspc/igvc-rover-master/tools/validation/robust/s1b_lane.py): **`1/4`** on a quiet machine (`0/4` under CPU load), isolating lateral deviation to the planner/escape behavior before lane-estimator tuning.

**Next.** Trace the straight-leg stop, tune, run all 12 S1 cases; add a rolling-grid A* for true dead ends (needed for S1 narrow cases and later stages).

---

## 8. Delegated Robustness Suites, Firmware Hardening & Data-Path Contracts (2026-11-26)

### 8.1 Firmware & Strict Static Validation
* **Fixed hardware/protocol bugs** in [firmware/esp32_motor_controller/include/config.h](file:///home/himayspc/igvc-rover-master/firmware/esp32_motor_controller/include/config.h), [firmware/esp32_motor_controller/src/main.cpp](file:///home/himayspc/igvc-rover-master/firmware/esp32_motor_controller/src/main.cpp), [firmware/esp32_arm_controller/include/config.h](file:///home/himayspc/igvc-rover-master/firmware/esp32_arm_controller/include/config.h), and [firmware/esp32_arm_controller/src/main.cpp](file:///home/himayspc/igvc-rover-master/firmware/esp32_arm_controller/src/main.cpp):
  * Reassigned `ENC6_B` from GPIO 39 to GPIO 21 so `ESTOP_PIN` exclusively owns input-only GPIO 39 (configured with `INPUT`, without `INPUT_PULLUP`), and shared the right-rear PWM bus between `M5`/`M6`.
  * Replaced blocking/unbounded `Serial.readBytes(payload, len)` RX parsing with a 5-state byte FSM that bounds-checks `rx_len <= sizeof(rx_payload)` before buffering and resynchronizes on header/XOR mismatch.
  * Added explicit 500 ms `WATCHDOG_TIMEOUT_MS` safety handling to the arm controller alongside the motor controller's 500 ms `/cmd_vel` neutral-brake watchdog.
* **Validator**: `python3 tools/validation/validate_workspace.py --strict-firmware` passes (`ALL CHECKS PASSED (0 warning(s))`). Note: `python3 -m pytest tests/ -v` passes `19/19` (with 3 live-ROS node tests skipped) when ROS is unsourced; when ROS 2 Jazzy is sourced it reports `21 passed, 1 failed` (`tests/test_math_formulas.py::test_local_planner_node_attractive_and_repulsive_behavior` still checks legacy APF behavior against the replaced rollout planner).

### 8.2 Simulation Encoder / IMU Contract (`data_path.py`)
* **Upgraded** [simulated_esp32_bridge.py](file:///home/himayspc/igvc-rover-master/src/igvc_simulation/igvc_simulation/simulated_esp32_bridge.py) with fractional-tick accumulation at **39,524 CPR**, Gaussian tick/IMU noise, optional Q14-quantized derived IMU publishing (`use_derived_imu`), `/estop` latch/clear handling, and the 500 ms `/cmd_vel` watchdog brake.
* **Suite** ([tools/validation/robust/data_path.py](file:///home/himayspc/igvc-rover-master/tools/validation/robust/data_path.py), run isolated on `IGVC_TEST_DOMAIN=52`, `IGVC_GZ_PARTITION=sub_52`): **`10/10` passed** (`50.0 sim-Hz` `/encoder_state`, `100.0 sim-Hz` `/imu/data`, `250` derived IMU msgs in `2.5 sim-s`, `enc=1.419 m` vs `gt=1.434 m` with integer ticks, `max_wheel_spread=5`, `imu_ax_std=1.1782`, forward/reverse/spin-left/spin-right signs, and `/estop` latch/clear).

### 8.3 Localization Drift & Checkpoint Gate (`loc_drift.py`)
* **Suite** ([tools/validation/robust/loc_drift.py](file:///home/himayspc/igvc-rover-master/tools/validation/robust/loc_drift.py), run isolated on `IGVC_TEST_DOMAIN=51`, `IGVC_GZ_PARTITION=sub_51`): **`8/8` passed**:
  * `straight_10m`: `gt=10.005 m`, `est=9.989 m`, `rmse=0.0223 m`, `final_err=0.0186 m`, `yaw_max=0.0 deg`.
  * `turn_90deg`: `rmse=0.0313 m`, `final_err=0.0487 m`, `yaw_max=1.13 deg` (vs `48.42 deg` wheel-only heading error if wheel odometry were integrated for yaw).
  * `slow_0.20ms_3m`: `final_err=0.0025 m`; `fast_0.55ms_3m`: `final_err=0.0182 m`; `slick_tile_mu03`: `final_err=0.0238 m`.
  * Checkpoint gate (`max_gate_m = 0.5 m`): `cp_correction_off` (`pose_err_m=0.495`, `emitted=0`), `cp_outside_gate_rejected` (`emitted=0`), `cp_inside_gate_snaps` (`post_snap_err_m=0.0`, `yaw_preserved=true`).

### 8.4 Vision & Camera Pipeline (`s2_camera.py`)
* **Updated** [camera_node.py](file:///home/himayspc/igvc-rover-master/src/igvc_perception/igvc_perception/camera_node.py), traffic signal lens geometry in [igvc_arena.sdf](file:///home/himayspc/igvc-rover-master/src/igvc_simulation/worlds/igvc_arena.sdf), and [traffic_signal_controller.py](file:///home/himayspc/igvc-rover-master/tools/simulation/traffic_signal_controller.py) to cover 1–5 m viewing angles (`±30°`) under arena directional lighting while rejecting random noise (`red_fill >= 0.35`, `area >= 700`).
* **Suites**:
  * `python3 tools/validation/stage_04_vision.py`: **`16/16` passed** (`0/50` clutter FPs).
  * `python3 tools/validation/verify_vision_stress_suite.py`: **`8/8` passed** (`0/100` clutter FPs).
  * `tools/validation/robust/s2_camera.py` (`IGVC_TEST_DOMAIN=53`, `IGVC_GZ_PARTITION=sub_53`): **`23/23` passed** (`QR CP01` ×3, `STOP` ×3, `Arrow LEFT` ×2, `Arrow RIGHT` ×2, `Speed 30` ×2, `Speed 50` ×2, `TrafficSignal RED/GREEN/AMBER` ×9 across `1.6 m / 0°`, `3.2 m / +30°`, `4.8 m / +30°`).

### 8.5 E-Stop & Watchdog (`s6_estop_watchdog.py`)
* **Suite** ([tools/validation/robust/s6_estop_watchdog.py](file:///home/himayspc/igvc-rover-master/tools/validation/robust/s6_estop_watchdog.py), run isolated on `IGVC_TEST_DOMAIN=54`, `IGVC_GZ_PARTITION=sub_54`): **`4/4` passed** (`--strict-firmware` exit `0`, 500 ms `/cmd_vel` watchdog brake `0.508 -> 0.000 m/s`, `/estop` latch holding `frozen=True` under resumed `/cmd_vel`, and explicit clear recovery `0.453 m/s`).

### 8.6 Robust Suite Documentation
* Added [tools/validation/robust/README.md](file:///home/himayspc/igvc-rover-master/tools/validation/robust/README.md) documenting all suites, commands, output JSON paths, and `IGVC_TEST_DOMAIN` / `IGVC_GZ_PARTITION` isolation.

---

## 9. Interface Contract Fixes & ESP32 Board Allocation (2026-11-26)

### 9.1 ESP32 Board Count Allocation (6 Physical Boards vs 3 Firmware Targets)
The hardware manifest lists multiple ESP32-WROOM-32 boards (6 total in bench inventory), while [firmware/](file:///home/himayspc/igvc-rover-master/firmware) currently contains 3 firmware targets:

| Board # | Assumed Role / Subsystem | Firmware Target | Status |
| :---: | :--- | :--- | :--- |
| 1 | Drive Motor + Encoder Controller (6× RMCS-5030 + 3× BTS7960, or Left/Primary) | `firmware/esp32_motor_controller/` | Active (`/dev/esp32_motor`) |
| 2 | 4-DOF Arm + 3-Finger Gripper Servo Controller (5× MG996R) | `firmware/esp32_arm_controller/` | Active (`/dev/esp32_arm`) |
| 3 | BNO085 I2C-to-UART IMU Bridge (Game Rotation Vector, ~0.5 deg/min drift) | `firmware/esp32_imu_bridge/` | Active (`/dev/esp32_imu`) |
| 4 | Secondary Drive / Split-Side Motor Controller (if 6 motors split across 2 boards) | — | **open question** |
| 5 | Power / Battery Telemetry & Hardware E-Stop / Safety Relay Monitor | — | **open question** |
| 6 | Bench Spare / Auxiliary Payload or LED/Signal Peripheral | — | **open question** |

### 9.2 Interface Contract Summary
* Routed `0x11` (`ArmCommand`) and `0x02` (`ArmFeedback`) in [serial_bridge_node.py](file:///home/himayspc/igvc-rover-master/src/igvc_control/igvc_control/serial_bridge_node.py) to dedicated `arm_port` (`/dev/ttyESP32_ARM`) instead of `ser_motor`, and gated serial IMU publishing behind `enable_imu_serial` (`imu_source == 'serial'` in [rover_bringup.launch.py](file:///home/himayspc/igvc-rover-master/src/igvc_bringup/launch/rover_bringup.launch.py)).
* Updated [docs/esp32_protocol.md](file:///home/himayspc/igvc-rover-master/docs/esp32_protocol.md) to match the firmware/code structs (`0x01`=29B, `0x02`=21B, `0x10`=8B, `0x11`=17B, `0x20`=40B).
* Defaulted [firmware/esp32_imu_bridge/src/main.cpp](file:///home/himayspc/igvc-rover-master/firmware/esp32_imu_bridge/src/main.cpp) to `enableGameRotationVector(10)` (`IMU_USE_GAME_ROTATION_VECTOR=1`, gyro+accel only to avoid motor/steel magnetic disturbance; heading drifts ~0.5 deg/min).
* Gated `checkpoint_id == 99` jump bypass in [pose_estimator_node.py](file:///home/himayspc/igvc-rover-master/src/igvc_localization/igvc_localization/pose_estimator_node.py) behind `test_mode` (default `false`; enabled in `simulation.launch.py` and `loc_drift.py`).
* Removed dead `rplidar_ros` branch in [sensors.launch.py](file:///home/himayspc/igvc-rover-master/src/igvc_bringup/launch/sensors.launch.py), kept `sllidar_ros2`, and added `camera_ros` gated by `enable_camera_driver` (default `false`).

---

## 10. Camera Lane Following, Planner Fixes, Coverage Plan (2026-11-27)

* **Planner** ([local_planner_node.py](src/igvc_planning/igvc_planning/local_planner_node.py)): the stall detector no longer fires on a moving carrot (progress reference resets when the goal moves > 0.20 m); a learned `yaw_gain` compensates the Gazebo skid-steer reaching about 0.65 of the commanded yaw rate; the lane cue is now a lateral goal shift `-(1.5*lat + 0.4*integral(lat))` (cap 0.8 m, gated by confidence, consistency, `|lat| <= 0.9`, goal within 60 deg of the lane); new `/speed_limit` subscription caps `v` (`<= 0` = no limit). `lane_enabled` now defaults to `True` and `lane_topic` to `/lane_offset_v2`.
* **Lane estimator** ([lane_estimator.py](src/igvc_perception/igvc_perception/lane_estimator.py), [lane_estimator_node.py](src/igvc_perception/igvc_perception/lane_estimator_node.py)): curved read-out with a world-frame boundary-pixel memory, arc-model tracker (coasting confidence capped by the measured confidence, hold 2 m / 4 s), lane width as the median of recent confident pairs. Added to `simulation.launch.py` and `rover_bringup.launch.py`. Root causes found by the Opus subagent: straight-chord extrapolation on 2.5-3 m radius curves (0.2-0.6 m lat error), over-confident coasting, a heading-only cue that barely moved the rover, first-pair lane-width learning, and a test harness hard-coded to domain 43 (cross-talk).
* **Tests**: `s1c_lane_course.py` (generated mixed, S-bend and U-turn courses, 8 colour variants, biases 0 and 0.6 m): camera ON **160/160** (worst 0.39 m of 0.47 m), camera OFF bias 0 passes 9/9, bias 0.6 fails 9/9 (the camera is what makes it pass). Lead re-run, mixed course: 16/16. `tests/test_lane_geometry.py` 33 passed. `harness.py` honours `IGVC_TEST_DOMAIN` / `IGVC_GZ_PARTITION`.
* **Known open**: `s1b_lane.py` bias 0.8 m: 20/23 (three right-turn cases at 0.47-0.52 m). Not tested on the RPi 5 or real hardware.
* **Coverage and delegation**: [COMPETITION_COVERAGE.md](docs/COMPETITION_COVERAGE.md) lists the union of the PoC task list and PoC scored stages; delegate briefs 3-5 in `docs/`. Rover design now assumes NO wheel encoders (brief 4).

---

## 11. Moving-obstacle yield, sign-action fixes, parking heading (2026-11-27)

* **Planner** ([local_planner_node.py](src/igvc_planning/igvc_planning/local_planner_node.py)): moving obstacles use stop -> measure -> wait -> cross. Velocity is learned only while the rover stands still (a 2D LiDAR centroid drifts with the viewpoint); stale re-sends from `dynamic_obstacle_node` are dropped; a track needs 6 sightings before it can stop the rover (wall edges flicker); measured-static tracks are ignored. `/speed_limit` is latched. New latched `/target_heading` (Vector3: waypoint x, y, yaw): at the waypoint the planner turns on the spot to the requested yaw.
* **State machine** ([task_state_machine_node.py](src/igvc_planning/igvc_planning/task_state_machine_node.py)): `ARROW_LEFT/RIGHT` were parsed as decision-zone branch tags, so arrow turns never ran (fixed); `/speed_limit` latched and cleared on start; parking waypoint publishes `/target_heading` (+x bay axis).
* **Verified (headless Gazebo, private domain, Gazebo ground truth)**: S2b signs **9/9**; S1 navigation **11/12** (narrow bridge passes alone and after the preceding case; one full-suite 90 s timeout from carried-over planner memory); S0 22 pass / 2 warn (stow-height conflict) / 0 fail.
* **Not passing**: S3 moving obstacle **2/8** (only "same direction ahead" and "parked in lane" pass; case 1 "crosses path (slow)" passed in three runs and failed in the last, clearance 0.00-0.11 m: the yield logic is marginal). The fast, head-on and close-to-start patrols are not feasible by waiting alone (patrol gap shorter than crossing time). S4 grasp **5/7**: both failures are the stow-height spec conflict (0.615 m vs 0.527 m). S5 parking **4/6**: reversed start 60 deg and cone-in-way 66 deg off the bay axis (limit 15), both stall 0.25 m from the bay centre; an attempt to start the turn at 0.30 m made them end 1.6 m off and was reverted.
* **Not validated**: encoder-less speed estimate (code and unit tests exist, kept out of this commit).

---

## 12. S3 evade, vision-guided grasp (2026-11-27)

* **S3 moving obstacle: 10/10 on one full run** (yield 5/5, avoid 3/3, stress 2/2 including a 0.4 m/s and a 0.8 m/s patrol); baseline before the change was 7/10. The planner now evades a measured mover that is on course for the spot it stands on (time-indexed clearance, reverse arcs) and has a direct closing-object probe on the LiDAR scan, because a head-on mover is split into fragments that never become a measured track. One full run only; several clearances are thin (0.13-0.15 m head-on and parked-in-lane).
* **S1 navigation 10/12 on the same tree**: ramp up/down and tunnel fail, and fail the same way with the committed planner. Cause not found; the uncommitted encoder-less changes (pose estimator, slip detector, simulated bridge) were live in the tree. Earlier S1 was 11/12.
* **Vision-guided grasp** ([task_state_machine_node.py](src/igvc_planning/igvc_planning/task_state_machine_node.py), [camera_node.py](src/igvc_perception/igvc_perception/camera_node.py), [s4b_vision_grasp.py](tools/validation/robust/s4b_vision_grasp.py)): the old PAYLOAD_GRASP used fixed joint angles and never used the camera; the camera looked for a green payload while the arena payload is red; the "Payload Station" waypoint (35, 0) was the payload's own position, so the state was never entered. Now: camera_node publishes `/payload_target` (`geometry_msgs/PointStamped`, arm_base_link frame, ground-plane ranging from the bottom edge of the colour blob; the stowed arm hides the top of the payload); the state machine creeps to find it, backs off if it is closer than 0.5 m from the arm base, raises the arm to the pre-grasp pose via `/solve_ik`, creeps to 0.25 m, then hands the averaged target to `/arm/target_pose` and calls `/arm/execute_pickup`. `/planner_pause` (`std_msgs/Bool`, latched) silences the planner meanwhile. No payload seen: fall back to the old fixed-pose sequence. Approach waypoint moved to (34.0, 0).
* **S4b result: 3/4.** Straight on, 0.25 m left, 0.25 m right with 10 deg yaw all lift the payload 0.155 m through the vision path (no fallback). "Starts close (arm 0.4 m from payload)" fails: the payload is off its pedestal before alignment starts. The stowed gripper reaches about 0.30 m ahead of the arm base: static probe, payload untouched at 0.425 m, pushed at 0.325 m.
* **Assumptions, not from any document**: payload 7 cm x 12 cm red cylinder on a pedestal 0.33 m high (`payload_radius_m`, `payload_height_m`, `payload_base_z_m`, `payload_hue_ranges` in camera_node). Set these when the real payload and station are known.
* **Contract rows still to add** to CLAUDE.md / AGENTS.md: `/payload_target` (camera_node -> task_state_machine_node), `/planner_pause` (task_state_machine_node -> local_planner_node), `/arm/target_pose`, `/arm/execute_pickup`, `/arm/status` (already used, not in the table). Not added yet: both files carry the Opus agent's uncommitted `/vo_speed` row.

---

## 13. S9 mission fixes, one-shot grasp, S12 and S11 results (2026-11-28)

Commits since de02cbd (newest first):

* `2759706` S9 head-on tunnel and parking entries (CP3e (23.7, -2.6), CP6a (39.8, -5.0)); return-leg waypoints CP7a (31.0, -0.8) and CP7b (15.0, 0.2); the SPEED_LIMIT sign cap ends at the next waypoint.
* `100ef82` no mover velocity learning or unmeasured-track yield while pitched or rocking.
* `e9e4d5d` straight 0.6 m back-off after the grasp before navigation resumes.
* `c9a0dae` S9 payload approach waypoint west of the payload, entered head-on (+x).
* `02f26db` S9 ramp and bridge fixes: zone mask in the closing probe, pitch range gate.
* `151dbc6` S12 early trigger: IDLE payload check at half scale with the arm mask, trigger range 1.5 m.
* `cb34d07` one-shot payload pick, carry to a deck holding area, release, stow.
* `6db845a` S2 stows the arm with the gripper closed (open fingers enter the camera view since `2abb7b8`).
* `4e6e588` lane end cost (return to the lane centre once the nose is clear).
* `a26a8d4` `speed_source:=flow` (opt-in) and the sim flow sensor.
* `56a4fe7` StallGuard for the encoder distance, default OFF.
* `90f4b14` S11 cone in lane, with and without the lane cue.
* `d9dbb34` S12 grasp from driving at 0.3-0.6 m/s caps.
* `d3c524d` S10 ramp sweep 12-50 deg and underpass (generated world, ASSUMED geometry).
* `268bce8` stall detour (lean 1.3 rad, at most 14 s) instead of a random escape.
* `92b4dbd` boundary polygon keeping; S7 boundary suite.
* `6fc8f31` bridge, ramp and tunnel centreline waypoints; checkpoint reset blocked 3 s after slip.
* `e7f03de`, `aaa28b6` small-item gate tests; gripper opening from `IGVC_SIM_GRIPPER_OPENING_M` (sim only, default off).
* `33e40b1` triggered payload tracking (IDLE and ARMED), halt at a confirmed standoff.
* `02f26db`, `c9a0dae`, `e9e4d5d`, `100ef82` as listed above.

Results (headless Gazebo, ground truth):

* **S1 navigation 12/12.** S5 parking **6/6**. S12 grasp from driving **6/6** (on `c9a0dae`). S4b vision grasp **4/4** (on `cb34d07` and `c9a0dae`). S2 camera **23/23** (after `6db845a`; the 19/23 regression came from the open finger swing). S2b signs 9/9 and S2c decision zone 7/7 (HEAD `4e6e588`).
* **S4b open issue:** the "starts close" case reports `lifted=False` and still passes with outcome secured. The sim grip-current check can pass with an empty gripper.
* **S9 full mission:** the run before the cap change got tunnel, grasp and parking right, reached CP6 at 429 s with 0 faults and 0.23 m pose error, and failed only on the 537 s time limit (return to CP0 not done). The two full runs with the cap change are **pending**; no pass is claimed.
* **S3 moving obstacle 8/10** (stress patrol at 0.4 and 0.8 m/s fails). **S10 ramp sweep 5/10** (same result on rerun). **S11 cone in lane 1/3** with the lane cue. **S7 boundary 2/3** (corner escape fails). **S4 arm grasp 5/7**: stow height kept at 0.615 m by user decision (arena tunnel 1.52 m high).
* `validate_workspace` 0 errors; `pytest` 180 passed (after `2759706`).
* **Not done:** S2b rerun with the cap change, S8 endurance, real-rover runs. Gripper width bias (7 cm read as 5.4-6.4 cm) is not fixed in sim.
