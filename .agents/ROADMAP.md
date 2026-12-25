# Development Roadmap & Task Tracker — IGVC Rover

> **Status Legend**: ⬜ Not started | 🟡 In progress | 🧪 Done in the simulator or on the host, NOT run on the real rover | ✅ Done and checked on the real rover | 🔴 Blocked
>
> **Master ground truth**: `CLAUDE.md` in the repo root. If this file disagrees, `CLAUDE.md` wins. Decision history: `docs/DECISIONS.md`.
> A task is marked 🧪 or ✅ only when `docs/DECISIONS.md` or the git log shows it. Nothing has run on the real rover yet, so no task is ✅ on hardware except where the note says so.
> **LAST UPDATED**: 2026-12-06.

---

## Current state (2026-12-06)

- **Hardware**: Raspberry Pi 5 + **one Arduino Mega 2560** (replaced the two ESP32 boards, 2026-11-27). **No wheel encoders** (Rhino IG32 motors, open loop). Speed = MTF-02P optical flow + ToF fused with the IMU. Heading = BNO085 yaw only. Mega firmware compiles and its protocol is tested on the host; it is **NOT bench-verified** on a wired board.
- **Acceptance for the PoC**: the **6 PoC benchmark maps** (`tools/validation/robust/poc_bench.py`, maps from `tools/sim/poc_maps.py`, no payload zone). All 6 pass = PoC done. Map 1 passes and maps 2 to 6 do not all pass (owner report 2026-12-06; no recorded all-pass run in the repo). The PoC is NOT done.
- **The PoC runs without the arm** (`arm_enabled` default `false`, decision 2026-12-05). The arm code is kept.
- **Planner**: rollout (DWA/DWB) planner. APF was retired on 2026-11-26.
- **QR codes** select the route only (LEFT / RIGHT / STRAIGHT; parser `igvc_planning/qr_route.py`). They do not correct the pose. A **LiDAR landmark fix** corrects drift (x, y only).
- **Bridge ramps are flush with the deck** in the simulator (2026-12-06). Ramp and bridge faults come first, moving obstacles second.
- **Crossing movers**: wait-and-dash (`igvc_planning/crossing_wait.py`: stop before the band, confirm motion at rest, learn the period, dash 0.2 s after it passes). Fixed in commit 7192818 (robust patrol estimate, never stops inside the band, no timeout handoff); owner report 2026-12-06: S9 passes (not re-run in the doc audit). On PoC maps 2 and 5 the rover holds before the mover until the run times out (short patrols). A `movers_enabled` switch is PLANNED, not implemented. Movers exist only on straight sections.
- **Tuning GUI** (`tools/tuning/igvc_tuner`, 178 parameters, live views, calibration runner, start / stop, E-STOP): tested on a PC against the simulator, not on the real rover (`docs/bringup/TUNING_GUI.md`).
- **Next steps**: flush-ramp and bridge faults, then the remaining PoC map failures (maps 2 to 6; the mover hold on maps 2 and 5), then the real-rover bring-up in `docs/bringup/BRINGUP_GUIDE.md`.

---

## Phase 0: Scaffolding & Environment

| # | Task | Status | Owner | Notes |
|---|------|--------|-------|-------|
| 0.1 | Install Ubuntu 24.04 on RPi 5 | ✅ | — | Already running |
| 0.2 | Install ROS 2 Jazzy on the Pi | ⬜ | — | `tools/setup_ros2_jazzy.sh`; guide: `docs/bringup/SETUP_RASPBERRY_PI.md`. Not confirmed on the Pi. |
| 0.3 | Create workspace & package structure | 🧪 | — | Packages `igvc_*` exist and build on the dev PC |
| 0.4 | Initialize git repo | ✅ | — | History in `git log` |
| 0.5 | Install PlatformIO for the Mega | ⬜ | — | `pip install platformio`; guide: `docs/bringup/SETUP_FIRMWARE.md` |
| 0.6 | Set up udev rules for USB devices | 🟡 | — | Rules written (`tools/99-igvc-rover.rules`, `tools/setup_udev_rules.sh`): `/dev/ttyMEGA`, `/dev/rplidar`, `/dev/ttyRPLIDAR`. Not confirmed on the Pi. |
| 0.7 | Verify `colcon build` succeeds on the Pi | ⬜ | — | Zero-warning build gate (it builds on the dev PC) |
| 0.8 | Procure camera | 🟡 | — | USB webcam FINGERS 722 is in the 2026-12-01 quotation (`docs/INVENTORY_FINAL.md`); field of view not published, measure it. See `docs/camera_recommendations.md`. |

## Phase 1: Sensor Bring-Up (real rover)

| # | Task | Status | Owner | Notes |
|---|------|--------|-------|-------|
| 1.1 | Wire the Mega and flash `firmware/mega_controller` | ⬜ | — | Pins in `config.h` are PROPOSED; see `docs/bringup/WIRING_HARNESS.md` |
| 1.2 | Verify BNO085 quaternion data on the Pi | ⬜ | — | `ros2 topic echo /imu/data`. Check the 5 V I2C tolerance of the breakout first. |
| 1.3 | RPLiDAR ROS 2 driver | 🟡 | — | `src/sllidar_ros2` is in the workspace (C1 launch exists); not run on the real LiDAR |
| 1.4 | Verify LiDAR scan | ⬜ | — | `ros2 topic echo /scan --once` |
| 1.5 | Drive one motor channel open loop (PWM pair) | ⬜ | — | **No encoders**: there is no PID loop and no tick test. Check direction and duty = speed / 0.74 m/s (full duty, V_FULL_DUTY_M_S). |
| 1.6 | Bench-test the MTF-02P flow sensor | ⬜ | — | Baud, level shifter, axis signs UNVERIFIED (`enable_flow_vo:=true`) |
| 1.7 | `serial_bridge_node` against the real Mega | 🧪 | — | Frame layer tested on the host (`tests/test_mega_firmware_protocol.py`, `tests/test_serial_bridge_single_port.py`); not run with a wired board |
| 1.8 | Camera node bring-up on the real camera | 🔴 | — | Blocked until the camera arrives |

## Phase 2: Localization

| # | Task | Status | Owner | Notes |
|---|------|--------|-------|-------|
| 2.1 | `pose_estimator_node` | 🧪 | — | Dead-reckoning: speed from flow + IMU (`speed_source:=flow`) and IMU yaw for heading. No encoders. |
| 2.2 | Test pose estimation with a manual push on the real rover | ⬜ | — | Push the rover, check `/pose` |
| 2.3 | Verify TF (odom → base_link) on the real rover | ⬜ | — | `ros2 run tf2_tools view_frames` |
| 2.4 | `slip_detector_node` | 🧪 | — | Motor model vs `/vo_speed` (no encoders) |
| 2.5 | `checkpoint_correction_node` | 🧪 | — | **LiDAR landmark fix** (x, y only), not a QR reset (changed 2026-12-03). The landmark map is the ASSUMED simulator layout. |
| 2.6 | Tune and validate in a real-world test | ⬜ | — | Drive a known rectangle, check the return error; calibrate `icr_x`, flow scale (`docs/REAL_ROVER_TUNING_GUIDE.md`) |

## Phase 3: Perception

| # | Task | Status | Owner | Notes |
|---|------|--------|-------|-------|
| 3.1 | `lidar_obstacle_node` | 🧪 | — | Filter → polar to Cartesian → cluster |
| 3.2 | Test obstacle detection with real objects | ⬜ | — | Place boxes, check `/obstacle_list` |
| 3.3 | `camera_node` (QR and signs) | 🧪 | — | QR text goes to the route parser |
| 3.4 | `dynamic_obstacle_node` | 🧪 | — | Track centroids, compute velocity |
| 3.5 | Sign detection on CPU | 🧪 | — | Pi 5 CPU only, no CUDA. Pi frame rate not measured. |
| 3.6 | Evaluate the Hailo-8L accelerator for YOLO | ⬜ | — | Optional |
| 3.7 | Lane estimator (colour-agnostic, soft guidance) | 🧪 | — | `lane_estimator_node`; the LiDAR keeps the veto |
| 3.8 | Side ToF sensors on all 4 sides | ⬜ | — | PLANNED, not bought, no topic. A new topic needs the owner's OK. |

## Phase 4: Planning & Control

| # | Task | Status | Owner | Notes |
|---|------|--------|-------|-------|
| 4.1 | `local_planner_node` (rollout planner) | 🧪 | — | Replaced APF on 2026-11-26. World-frame obstacle memory 30 s. |
| 4.2 | Static obstacles: side choice, back-off, detour, boundary polygon | 🧪 | — | Simulator only (`tools/validation/robust/s1_navigation.py`, `s7_boundary.py`) |
| 4.3 | Local-minima escape | 🧪 | — | Escape waypoint, detour latch, geometric back-off. A rolling-grid A* is planned, not written. |
| 4.4 | `task_state_machine_node` | 🧪 | — | Traffic rules (stop sign 3 s, RED/AMBER wait for GREEN), QR route choice, parking |
| 4.5 | Crossing movers: wait-and-dash | 🟡 | — | `crossing_wait.py`, fixed in 7192818; S9 passes (owner report 2026-12-06). PoC maps 2 and 5 still hold before the mover until timeout. Movers only on straights. `movers_enabled` switch PLANNED, not written. |
| 4.6 | Bridge ramps flush with the deck, ramp and bridge faults | 🟡 | — | Simulated ramps made flush on 2026-12-06 (the owner says the real ramps are flush); faults come before movers |
| 4.7 | Teleop (keyboard/joystick) | ⬜ | — | `teleop.launch.py` exists; not run on the real rover |
| 4.8 | Arm IK and one-shot pick and place | 🧪 | — | Simulator only; **off for the PoC** (`arm_enabled:=true` turns it on). The code drives a 3-DOF arm (`arm_dof` 3, wrist fixed); link lengths of the real arm are pending (ASSUMED 0.15 / 0.14 / 0.08 m). |
| 4.9 | Drive all 6 motors open loop | ⬜ | — | Skid steer; 2 PWM pairs, all motors on a side get the same duty |

## Phase 5: Integration & Testing

| # | Task | Status | Owner | Notes |
|---|------|--------|-------|-------|
| 5.1 | Full system launch on the real rover | ⬜ | — | `ros2 launch igvc_bringup rover_bringup.launch.py` |
| 5.2 | **PoC benchmark maps: all 6 pass** | 🟡 | — | **The PoC acceptance.** `python3 tools/validation/robust/poc_bench.py all` (Gazebo, one suite at a time). Map 1 passes; maps 2 to 6 do not all pass (owner report 2026-12-06). |
| 5.3 | Terrain challenge (ramp / bridge) | 🟡 | — | Simulator ramp sweep `s10_ramp_sweep.py`; real ramp angle and tyre friction unknown |
| 5.4 | Decision zone: QR to route | 🧪 | — | LEFT / RIGHT / STRAIGHT parser; simulator only |
| 5.5 | Grasp test | ⬜ | — | Out of scope for the PoC (arm off) |
| 5.6 | Full competition run simulation (S9) | 🧪 | — | `s9_mission.py`; no payload zone in the PoC maps |
| 5.7 | Reliability testing (10 consecutive runs) | ⬜ | — | Zero manual intervention target |

## Phase 6: Competition Prep

| # | Task | Status | Owner | Notes |
|---|------|--------|-------|-------|
| 6.1 | Parameter tuning on the competition surface | ⬜ | — | Motor model, flow scale, planner gains, speed limits (`docs/REAL_ROVER_TUNING_GUIDE.md`) |
| 6.2 | Battery endurance test | ⬜ | — | 4S LiFePO4 12.8 V 12 Ah (`docs/BOM_FINAL.md`); battery divider ratio 4.0 is a placeholder |
| 6.3 | Emergency scenarios | ⬜ | — | E-stop (pin 30 and frame `0x12`), 500 ms watchdog, sensor failure, serial disconnect. `s6_estop_watchdog.py` covers the simulator. |
| 6.4 | Documentation for judges | ⬜ | — | Update the report with final values |

---

## Critical Path

```
Mega firmware on a wired board → serial_bridge (cmd_vel, IMU, flow, E-stop) → pose_estimator (flow + IMU) → local_planner → autonomous driving
     ↓
LiDAR driver → obstacle detection → planner integration
     ↓
Camera → QR route choice + signs + lane cue → state machine
```

**The `serial_bridge_node` and the Mega firmware are the keystone**: nothing works on the rover without a reliable Mega ↔ RPi link.
The simulator uses `simulated_mega_bridge` in place of the Mega. Do the real-rover bring-up in the order of `docs/bringup/BRINGUP_GUIDE.md`.
