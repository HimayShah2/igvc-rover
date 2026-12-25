# Decisions and working preferences

For whoever works on this rover next. Part A lists the design decisions taken since the start (2026-11-19), with the reason and the current state. Part B lists how this team works, so new work follows the same rules.

Where a decision is in a commit, the commit hash is given. Test counts in the State column (S2 23/23, S2b 9/9, S4b 4/4, S9 2/2, S11 1/3, S12 6/6 ...) are from simulator runs of 2026-11-28, before the encoder removal, the 3-DOF arm, the no-arm PoC and the PoC benchmark maps. They are NOT the current state: re-run before you quote them. Nothing ran on the real rover. Status and numbers: [COMPETITION_COVERAGE.md](../archive/2026-12-06/docs/COMPETITION_COVERAGE.md) and [HANDOVER.md](../archive/2026-12-06/docs/HANDOVER.md). Spec mismatches between the reports and the build: [SPEC_CONFLICTS.md](../archive/2026-12-06/docs/SPEC_CONFLICTS.md).

## Part A: decision log

### Platform

| Date | Decision | Why | State |
|---|---|---|---|
| 2026-11-19 | **Raspberry Pi 5 (16 GB)**, not the Jetson Orin Nano from the report | The Pi 5 is what the team owns | Final. No CUDA/TensorRT anywhere; vision on CPU (optional Hailo-8L). |
| 2026-11-19 | **Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic**, not 22.04/Humble | Matches the Pi 5 image; Humble packages do not fit | Final. Python 3.12, no `distutils`, `ament_python`. |
| 2026-11-19 | Wheel radius **0.10 m** (report said 0.075 m) | Measured/planned wheels are 200 mm | Kept; the mech team can change it in ONE file, `src/igvc_description/config/robot_geometry.yaml` (73667b6). `tests/test_geometry_consistency.py` fails if files disagree. |
| 2026-11-19 | **IMU is the only heading source**; wheels give distance only | Skid-steer wheels scrub in turns | Final. Heading is never reset. Since 2026-12-03 QR codes do NOT correct x, y either (a LiDAR landmark fix does; see Part A, Electronics and Software design). |
| 2026-11-28 | **No GPS** | 2-5 m GPS accuracy is useless in a ~40 m arena | Recommendation; open if the rules allow GPS. |

### Electronics

| Date | Decision | Why | State |
|---|---|---|---|
| 2026-11-19 | STM32 (report) -> ESP32 boards | Team had ESP32s | **Superseded** on 2026-11-27. |
| 2026-11-27 | **One Arduino Mega 2560 replaces both ESP32 boards** (29eba6d, bb01f05) | One board, one USB port (`/dev/ttyMEGA`), board in hand | Firmware in `firmware/mega_controller` compiles (RAM 15.7 %, flash 7.6 %, `pio run` 2026-12-06); its byte protocol is tested against the Python bridge on the host. **NOT bench-verified on a wired board** (firmware README, `config.h`: pins PROPOSED, no board wired). A 2026-11-29 commit message says "bench-verify"; the firmware README is the source and says it is not verified. The ESP32 firmware is retired and archived in `archive/esp32/`. |
| 2026-11-29 | **Mega I2C timeout & SHTP FIFO drain for BNO085** | BNO085 I2C transactions hung AVR `Wire` without `setWireTimeout(25000, true)`; unread FIFO caused reports to stall | Code only (100 kHz I2C, SHTP report drain in `loop()`). The "50-70 Hz continuous streaming on hardware" claim of that commit is NOT confirmed by the firmware README: treat it as unverified until re-tested on the wired board. |
| 2026-11-27 | **No wheel encoders.** Open-loop drive (duty = speed / 0.628 m/s) | Encoder motors cost more; budget Rs 40,000 | The Mega sends ticks = 0. Motors bought 2026-12-01: Rhino IG32, no encoder (`INVENTORY_FINAL.md`). Since 2026-12-04 the node supports only `speed_source` `flow` (launch default) or `fused`; `encoders` raises an error. Option still open: two encoder motors; see the archived HANDOVER section 5. |
| 2026-11-27 | **Battery voltage** through a resistor divider into one Mega analog pin, frame `0x03` at 5 Hz | Motor speed falls as the battery sags; the motor model needs it | Divider ratio 4.0 is a placeholder. `use_battery_voltage` default `false`. |
| 2026-11-28 | **Soft E-stop frame `0x12`**, sent on change and at 2 Hz; Mega latches on `1` or an open pin 30 | One E-stop path for software and hardware | Not bench-tested. |
| 2026-11-28 | **MicoAir MTF-02P optical flow + ToF** under evaluation as the encoder replacement | Ground speed measured directly, not from the motor command | Bought in the 2026-12-01 quotation (`INVENTORY_FINAL.md`). Mega side written (MicoLink parser, frame `0x04`) and Pi side written (`serial_bridge_node`, `enable_flow_vo`, default false); axis signs, baud and level shifter are UNVERIFIED (nothing ran on a real sensor). |
| 2026-11-27 | Battery 4S LiFePO4 12.8 V (12 Ah in BOM_FINAL; 20 Ah in older docs) | 3S LiPo sags under six motors on ramps | Re-check with real prices. |
| 2026-12-03 | **Motors are Rhino IG32 (no encoder); 4 BTS7960 modules on 2 PWM pairs** | Owner quotation 2026-12-01 | Replaces the RMCS-5030 / 3 modules in older docs (`INVENTORY_FINAL.md`). CLAUDE.md corrected 2026-12-06. |
| 2026-12-08 | **One BTS7960 module per motor (6 modules, 3 per PWM pair); the Pi has its own 4-cell battery shield** | Owner | Replaces the 4-module 2 + 1 split. No pin or firmware change. The owner has 6 modules and 6 inline 10 A fuses. The Pi is off the motor bus and ties to the rover only by USB. Wiring: `docs/bringup/WIRING_HARNESS.md`, `WIRING_CARD.md`. Fan-out and logic current are UNMEASURED. |
| 2026-12-17 | **2x Rhino MD20Amp single-channel drivers (Robokits), one per side, replace the 6 BTS7960 modules** | Owner | The 3 motors of a side are in parallel on one driver (22.5 A at max load, driver 20 A continuous: RISK; the 6 inline 10 A motor fuses stay). Pins: left `PWM` 5, `DIR` 2; right `PWM` 6, `DIR` 7. No logic buck. E-stop: left driver `5V` pin -> switch -> `SLP` of both drivers (UNVERIFIED on the board; fallback: relay in the battery feed, owner decides). Driver supply fuse 30 A each is RECOMMENDED, owner decides. Board pinout UNVERIFIED (exact page not found). Updated: `WIRING_HARNESS.md`, `WIRING_CARD.md`, `WIRING_NETLIST.md`, figures 7, 10, 14. Not updated: figures 2, 4, 12 and `protection_*` (listed in `WIRING_HARNESS.md` section 12). |
| 2026-12-03 | **Speed = MTF-02P flow + ToF (Mega UART, level shifter, MicoLink) fused with the IMU (`speed_source` `flow`); heading = BNO085 yaw only** | No wheel encoders | Default since 2026-12-04. Not run on the real rover. |
| 2026-12-24 | **LiDAR view: 230 deg mounted, 200 deg for the obstacle clusters** | The real LiDAR sees 230 deg (`robot_geometry.yaml` `lidar_fov_deg`: URDF scan, planner memory, mover gates). At 230 deg the rover turned the wrong way after the NAV STOP on the competition map, so the clusters use `scan_fov_deg` 200 (`rover_params.yaml`) | Owner 2026-12-23 and 2026-12-24. Change both values together |
| 2026-12-24 | **Bottom camera not used for lanes** | Owner: "bottom camera is useless right now". Lane code is off by default (`lane_enabled` false). The bottom camera starts only with `down_camera:=true` (default false) and feeds zone-edge detection when `zone_detect` or `axis_fixes` need it | Lane code kept, not deleted |
| 2026-12-23 | **Movers on by default on the rover** | Owner: moving obstacles can appear anywhere. `movers_enabled` defaults to true in `rover_bringup.launch.py` and `sensors.launch.py`; `simulation.launch.py` keeps false | Real-rover test still open |
| 2026-12-03 | **Side ToF sensors on all 4 sides: planned** | Cover the blind sides of the 160 deg LiDAR | Not bought, not wired, no topic. A new topic needs the owner's OK. |
| 2026-12-03 | **Real arm is 3-DOF (waist, shoulder, elbow) + gripper**, no wrist | Owner mechanical design | `ARM_HAS_WRIST 0` in `config.h`; `arm_dof` 3 in `robot_geometry.yaml` (IK, manipulator and grasp plan drive the arm as 3-DOF with the wrist fixed at `arm_wrist_fixed`). The simulator URDF still has the wrist joint. Link lengths pending (ASSUMED 0.15 / 0.14 / 0.08 m). |
| 2026-12-05 | **The PoC runs WITHOUT the arm** | Budget | `arm_enabled` default `false` in the launch files; arm code kept. Switch: `arm_enabled:=true`. |

### Software design

| Date | Decision | Why | State |
|---|---|---|---|
| 2026-11-26 | **Rollout (DWA/DWB) planner replaces APF** (faed263) | APF trapped in local minima, oscillated, ignored the footprint | Final. World-frame obstacle memory (30 s) because the LiDAR sees only 160 deg. |
| 2026-12-03 | **QR codes only select the route (LEFT / RIGHT / STRAIGHT), never the pose** | The course has at most one or two QR boards | Parser `igvc_planning/qr_route.py` (dictionary based). The QR pose reset was removed. |
| 2026-12-03 | **LiDAR landmark fix resets drift** (x, y only) | Without encoders the dead-reckoning drifts | `checkpoint_correction_node` + `scan_match.py`. The landmark map is the ASSUMED simulator layout. |
| 2026-12-05 | **Crossing movers: wait-and-dash** (stop before the band, confirm motion at rest, learn the period, dash 0.2 s after it passes) | Owner design (reason not recorded in the repo) | `igvc_planning/crossing_wait.py`, fixed in 7192818 (robust patrol estimate, never stops inside the band, no timeout handoff). Owner report 2026-12-06: S9 passes; on PoC maps 2 and 5 the rover holds before the mover until the run times out (short patrols). Not re-run by the doc audit. Simulator only. A `movers_enabled` switch is PLANNED, not implemented. |
| 2026-12-06 | **Bridge ramps are flush with the deck** (owner statement; the date is the date it was recorded here, the decision date is not in the repo) | Real bridge build | The simulated bridge ramps are the test model; ramp and bridge faults come before moving obstacles. |
| 2026-11-26 | **Camera = soft guidance, LiDAR = hard safety** | A wrong lane reading must never drive the rover into an obstacle | Lane cue shifts the goal / adds a cost; LiDAR rollouts keep the veto. Lane guidance is optional (the arena may have no lines). |
| 2026-11-27 | Speed without encoders: **`fused`** = motor model x battery x turn factor, corrected by `/vo_speed` (8965541) | No encoders | Code and launch default is now `flow` (see the `flow` row). `fused` stays available. Nothing verified on the floor. |
| 2026-11-28 | **`flow`** speed source: 1-D Kalman [v, accel bias], IMU predict, flow update, motor model at LOW weight (a26a8d4) | Team asked for flow + IMU with little trust in the motor model | Default `speed_source` since 2026-12-04. Sim flow sensor is ON by default in `simulation.launch.py` (`sim_flow:=false` or `IGVC_SIM_FLOW=0` turns it off). |
| 2026-11-28 | Camera VO (`use_camera_speed`) **off by default** | In sim it was not better than the motor model on flat texture | Reconsider with the real camera and floor. |
| 2026-11-28 | **Boundary polygon** in the planner (92b4dbd) | Rule: do not cross the arena boundary | Fence layout ASSUMED (16 x 3 m). |
| 2026-11-28 | **Lane end cost** (4e6e588) | Return to the lane centre quickly after a cone | S11 still 1/3 (overshoot while dodging). |
| 2026-11-28 | Sign speed cap **ends at the next checkpoint** (2759706) | Cap held to the end made the return leg too slow | S9 2/2 after it. |
| 2026-11-28 | **Traffic rules** (752c319, beaffec): stop sign = stop, fixed 3 s hold, then drive on; RED/AMBER = hold until a confirmed GREEN (the RED -> GREEN change), safety limit 60 s | Like real traffic. A GREEN light seen past a stop sign must not cut the stop short | S2b 9/9 in 4 of 4 runs. `signal_hold_max_s` (<= 0 = wait for GREEN only). |
| 2026-11-28 | **The arm stays at the stow pose, out of the camera view, except during the grasp** (team rule) | An arm in view hides signs or reads as one (red arm = false stop sign) | Tests must stow at `grasp_plan.STOW`, gripper closed (S2, S2b). |
| 2026-11-28 | S9 waypoints enter the **tunnel and parking head-on**, plus return-leg waypoints | Diagonal entries hit walls and pylons | S9 2/2. |
| 2026-12-05 | **PoC acceptance = the 6 PoC benchmark maps** (`tools/validation/robust/poc_bench.py`, maps from `tools/sim/poc_maps.py`, no payload zone, no arm); all 6 pass = PoC done | Owner decision | NOT met: owner report 2026-12-06: map 1 passes, maps 2 to 6 do not all pass. No document may say the PoC is done. |
| 2026-12-06 | **Tuning GUI** (`tools/tuning/igvc_tuner`, PyQt5): 178 parameters with help, geometry and mounts, live LiDAR / map / velocity / topic / camera views, calibration runner, start / stop, E-STOP | One window for the whole team instead of YAML edits | Tested on a PC against the simulator only. `docs/bringup/TUNING_GUI.md`. It publishes only `/estop`. |
| 2026-12-06 | **JPEG camera topic `/camera/image_annotated/compressed`** behind `compress_camera` (owner OK) | The raw annotated image is about 7 MB/s: too much for Wi-Fi | Default true in `sensors.launch.py` (rover), false in `simulation.launch.py`. Needs `ros-jazzy-image-transport` + `ros-jazzy-compressed-image-transport`. In CLAUDE.md section 3. |
| 2026-12-06 | **`require_route`** parameter of `task_state_machine_node` | The built-in route is the Gazebo arena course and must never drive a real rover | Default `false` on master (the simulator and the tests need the built-in course); the `real-rover` branch sets `true`: no route = ERROR and IDLE. |
| deferred | **Trigger-gated perception** (run signs, QR, VO, lane only when needed) | Save Pi CPU | Do at the end, after all stages pass. |

### Arm and payload

| Date | Decision | Why | State |
|---|---|---|---|
| 2026-11-28 | **Arm occlusion is solved in software**, not by moving the camera | One fixed camera on the top plate; the arm will always be partly in view. The team rejected "move the camera / change the stow" | `arm_view.py`: arm FK + `/arm_feedback` predicts the arm mask in the image. |
| 2026-11-28 | **One-shot pick** (FIND -> APPROACH -> SETTLE -> IK -> REACH), no creep/align loops (cb34d07) | The staged creep was slow and fragile | S4b 4/4, S12 6/6. |
| 2026-11-28 | **Holding area beside the arm** (for `grasp_mode` `ik`; the waypoint mode uses the payload-area slots, 2026-12-23) (x 0.02, y 0.19 m in `arm_base_link` now, `robot_geometry.yaml`; first x 0.03, y 0.16 for the 4-DOF arm), not behind it | The team wanted "behind the arm", but the waist is limited to +-90 deg, so every point behind is unreachable | ASSUMED; needs a rim on the real deck. |
| 2026-11-28 | **Stow with the gripper closed** (6db845a) | Open fingers swing into the camera view (this broke S2 to 19/23) | S2 23/23. |
| 2026-11-28 | **Stow height 0.615 m kept** (option C), above the 0.527 m PDF rule | Arena openings 1.22 m wide, tunnel 1.52 m high; no stow pose meets all limits | Written exception; S4 reports 5/7 for it. |
| 2026-11-28 | Gated pick (gripper opening check) **parked** in `.claude/parked/` | Camera width bias (reads 7 cm as 5.4-6.4 cm) | Redo pixel-to-size calibration on the real rover. |
| 2026-12-03 | **Servo model: RKI-1248** for all arm servos (replaces MG996R / DS3218) | More torque: 1.52 N.m at 6 V; needs a 6-7.4 V rail | Decided (`INVENTORY_FINAL.md`). Stall current not stated. |
| 2026-12-23 | **Mega ramp and position estimate** (`firmware/mega_controller/include/arm_ramp.h`): each `0x11` pose is a waypoint; the Mega reports its ramp state as the joint estimate (`0x02` v2, 34 B, 20 Hz); `0x13` ArmConfig sets the rates | The servos have no position feedback, so the Pi cannot see where the arm is | Firmware compiles and matches the Python mirror step for step (`tests/test_arm_ramp.py`). Not bench-tested. The estimate is right only while the loaded servo is faster than the ramp (not measured). |
| 2026-12-23 | **Fixed-pose waypoint grab** is the default (`grasp_mode` `waypoint`): poses computed once from the nominal spot, no per-pick IK, camera not used while the arm moves; every object goes to its own payload-area slot; one re-grip; re-find before the next pick | The arm often blocks the camera view; per-pick IK was slow and fragile | Competition-map run of 2026-12-24: 1 of 2 objects carried. Open: the second object is not re-found after the first pick (CLAUDE.md 4.D). |
| 2026-12-23 | **Range from the LiDAR, bearing from the camera** (`igvc_planning/payload_lidar.py`); the payload detector masks the rover's own body (`payload_self_mask`) | Owner rule: the image gives no range; the LiDAR gives it (owner 2026-12-23) | Simulator only. Station leave rule: skip the station when no object was confirmed, or after a failed pick. |
| 2026-12-23 | **Payload-area rim** on the deck (ASSUMED 3 cm walls, 1.5 cm front lip, `deck_rim_*` in `robot_geometry.yaml`, URDF arg `with_rim`) | Keeps each payload in its slot during the carry | Owner planned it for the real rover. Not built. Dimensions ASSUMED. |

### Values from the team (not in any rulebook text we have)

Arena (approximate): underpass 10 x 4 x 8 ft (L x B x depth), narrow passage 10 x 4 ft, tunnel 15 x 4 x 5 ft. Budget Rs 40,000 excluding the Pi 5, LiDAR, BNO085 and the controller. Payload mass and size: unknown (sim assumes a red 7 x 12 cm cylinder on a 0.33 m pedestal). Ramp: sweep 12-50 deg as the rulebook suggests; real angle and tyre friction unknown.

## Part B: how this team works

These are the owner's preferences. Keep them.

**Testing and honesty**
- **Done means it ran.** A change is done only when the test ran and passed. Report real measured numbers only; never a guess presented as a result.
- Every number says where it came from (suite, commit, date). Mark guesses as **ASSUMED** and things not run as **not verified**.
- Commit messages say what is NOT yet verified.
- Before every commit: `python3 tools/validation/validate_workspace.py` (zero errors). For code changes, also `pytest` (workspace sourced).
- **One Gazebo suite at a time** on a machine (`flock` on a shared lock file). Parallel simulations starve the CPU and give false failures.
- Work order: **every stage passes on its own first**, then integration (S9). Functionality over speed: Pi CPU budgets are targets, not pass/fail gates.

**Repository rules**
- [CLAUDE.md](../CLAUDE.md) and [AGENTS.md](../AGENTS.md) are the ground truth (hardware, topic contract, maths) and must stay byte-identical.
- Topic names and types follow CLAUDE.md section 3. New topics are added to that table first.
- Commit and push to `origin master` as each tested change lands, so work is not lost.
- Do not commit generated textures (`_tmp_*.png`), `.claude/worktrees/` or `.claude/parked/`.
- Never kill processes by pattern (`pkill -f`, `killall`): kill only the PIDs you started.
- Do not invent hardware or APIs. If a fact is unknown (pin, datasheet, rule), say so and ask.

**Engineering preferences**
- Solve problems in software before asking for hardware changes (example: arm occlusion).
- Keep one source of truth for geometry (`robot_geometry.yaml`).
- Keep simple, explainable logic: no hidden retries, no loops that hide a failure. A real failure is logged and the mission goes on.
- Hardware facts must come from the real part, not from CAD or a report.

**Working with AI assistants** (this repo was built with Claude Code)
- The lead session plans and checks; subagents write the code. At most two subagents at a time (cost).
- A subagent report is data, not proof: check the diff and rerun the test.
- Replies in plain, short English (ASD-STE100 style).
- Do not change the S9 mean-speed or timeout formula to make S9 pass.
