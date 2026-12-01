# Plan: next phase (decisions applied 2026-11-27)

Nothing here has been run; "findings" come from reading code.

## 1. Summary and order logic

Phase 0 comes first because later stages depend on it: S3 needs ego-motion to separate movers from static scenery, S5 needs a precise creep, and boundary keeping and the 3-minute run need bounded drift. Phase 0b deploys the real stack headless on the Pi early, so tuning meets real CPU limits. Then S3, S5, S4 logic, course features, full mission. Rules: one sim on domain 43, no edits during a run, literal PIDs, fixed thresholds, results logged before each small commit.

## 2. Phases

### Phase 0: encoder-less speed backbone

Findings:
- **Test bug.** `odo_fused.py` drives +x from (0,0) in the full arena, and `cone_1` (r 0.15 m) at (3.2, -0.35) is inside the 0.367 m half-width. That likely explains the stop at about 3 m even with encoders.
- **Texture-less floor.** Floor, carpet and tapes are flat colours, so `GroundSpeed` gives quality 0. On tapes parallel to travel there is no forward feature (aperture problem): about 0 shift reported with high confidence. This may explain "camera worse than model". Hypothesis only.
- **Circular baseline.** The sim plant follows `/cmd_vel` with no voltage effect, so the 0.5 % model-only result says nothing about the real rover.
- **No real `/battery_voltage`.** It is not in the protocol, the firmware or `serial_bridge_node.py`.
- **`/encoder_state` users.** `slip_detector_node`, `serial_bridge_node` (whose message also carries the E-stop state), `dashboard_node`, `s6_estop_watchdog.py`, `data_path.py` and the old `verify_*.py`. Without encoders, `/slip_ratio` and the S6 freeze check lose their input.
- **Contract gap.** `/vo_speed`, `/battery_voltage` and `/target_heading` are not in the frozen contract.

Tasks (lead):
1. In `odo_fused.py`, use a stripped world (ground plane only, as in `s3_dynamic.make_world`) and a variant with a textured floor tile (noise albedo PNG, 1-2 cm grain). Take ground truth from `dynamic_pose`.
2. In `simulated_esp32_bridge.py`, add opt-in battery-sag scaling of the twist and an N-second camera dropout (`slick_slip_gain` exists).
3. Cases: straight 0.3 and 0.6 m/s (10 m), stop-go, S-curve, 12 deg ramp (pitch correction on/off), slick, rough, sag 12.0 to 10.8 V, 5 s dropout. Configs: encoders, model, fused, fused on the textured floor.
4. Pass (proposed): distance error <= 3 % flat and <= 5 % ramp/slick/sag/dropout; mean speed error <= 0.05 m/s; speed 0 within 0.5 s of a stop; fused no worse than model on texture, otherwise the camera term defaults off.
5. In `slip_detector_node`, set slip = |v_model - v_vo| / (v_model + eps). Keep the 0x01 frame (E-stop byte, ticks zero) so S6 still works.

Sim versus real: the textured tile shows only that the code is correct; real validity needs a floor test (section 5).

Go/no-go for `speed_source: fused` in `rover_bringup.launch.py`: (a) all flat cases pass, (b) fused no worse than model on texture, (c) S1 at 11/12 or better with `fused`, (d) a real voltage path exists or `set_battery` is disabled. The sim launch may flip once (a)-(c) hold.

| Time | Who | Commit |
|---|---|---|
| About 1 day | Lead. Opus consult on the aperture problem (gate quality on gradient isotropy). Haiku for tables. | "localization: encoder-less speed fusion + valid odo test" |

### Phase 0b: deploy the real stack on the Pi 5, headless

The Pi 5 is for deployment only; all simulation stays on the laptop. The Pi runs the real stack headless (no GUI, no RViz) on the real LiDAR, camera, BNO085 and ESP32s, `use_sim_time:=false`.

Tasks:
1. Ubuntu 24.04 Server, Jazzy arm64 debs, build; check `cv2`/`numpy`/zbar imports and the udev aliases (lead).
2. Deployment launch: `sensors.launch.py` (sllidar, BNO085 via the ESP32 bridge, camera driver) plus `rover_bringup.launch.py` (serial_bridge, pose_estimator, checkpoint_correction, slip_detector, lidar_obstacle, dynamic_obstacle, local_planner, lane_estimator, visual_odometry, camera_node, task_state_machine, arm IK/manipulator). Add `speed_source` and rate arguments; occupancy mapping off.
3. Laptop pre-check: same nodes pinned to 4 cores (`taskset -c 0-3`) on bag replay or the laptop sim. It ranks node costs only; laptop cores outrun Cortex-A76.
4. `tools/bringup/pi_budget.sh` (haiku), run over SSH: `pidstat -u -r -p <pids> 1`, `vcgencmd measure_temp` / `get_throttled`, `ros2 topic hz` (/scan, /camera/image_raw, /imu/data, /lane_offset_v2, /vo_speed, /pose, /cmd_vel), `ros2 topic delay`, and the planner cycle time from `plan_step`. Keep Pi bags short (raw 640x480 at 30 Hz is about 28 MB/s).
5. Budgets (proposed): CPU <= 250 % of 400 %; RAM <= 4 GB; planner 10 Hz, p95 cycle <= 50 ms; lane and VO >= 15 Hz; /pose 50 Hz; /scan 10 Hz; frame to /cmd_vel <= 150 ms; no throttling after 10 min.
6. Cuts if over budget, in order: VO BEV res 0.02 at 10 Hz; 320x240 lane; sign/QR at 5 Hz near the decision zone; coarser LiDAR memory. No node imports YOLO.
7. Wheels-up bench test (/cmd_vel to ESP32, watchdog, E-stop, IMU yaw, obstacle list), then the Phase 0 floor cases.

Risks: USB power and bandwidth, serial naming, aarch64 wheels and numpy/opencv on Python 3.12, throttling without a fan, no RTC battery.

Unverifiable until the physical Pi and sensors exist: every number in steps 5-7; camera, lane, VO and sign budgets wait for the camera (not procured).

| Time | Who | Commit |
|---|---|---|
| Pre-check half a day; 1 day once the hardware is wired | Lead; haiku for the script | Launch arguments + script, then a results row |

### Phase 1: S3 moving obstacle

Arithmetic, to be scripted in `s3_feasibility.py` (haiku):
- To cross a patrol line, the rover clears 2 x (0.25 + 0.10) + 0.954 = 1.65 m. From rest (a = 0.8, v max 0.6) that takes about 3.1 s.
- A 3 m patrol leaves the rover's y-band (0.72 m half-width) clear for 2 x (1.5 - 0.72) / v_obs per turnaround:

| v_obs | Clear gap | Verdict |
|---|---|---|
| 0.4 m/s | 3.9 s | Feasible, 0.8 s margin (matches the marginal passes) |
| 0.5 m/s | 3.1 s | No margin (two patrols) |
| 0.6 m/s | 2.6 s | Infeasible by waiting (close to start) |
| 1.0 m/s | 1.6 s | Infeasible by waiting (fast) |

Head-on in the lane never clears by waiting.

Proposed cases (pass: goal reached, clearance >= 0.10 m):
- **Yield, one-shot movers:** slow, fast, close to start, 45 deg, two in sequence.
- **Avoid:** head-on (0.733 + 0.5 + 0.2 = 1.43 m fits a 1.8 m lane), parked-in-lane.
- **Back-and-forth stress,** reported separately: fault only if clearance < 0.10 m while the rover closes faster than 0.05 m/s.

Detector fix (lead, Opus consult): detect movers inside the planner from the world-frame LiDAR memory, as clusters on cells seen free in the last 1 s. Fit velocity on the free-to-occupied front over at least 0.5 s, so no stop is needed to measure. Static scenery never flips free to occupied, which removes the flicker. Keep a predicted track after a mover leaves the 160 deg FoV, and retire `dynamic_obstacle_node` from the planner path. Make the arena Stage 5 mover kinematic and drive it through `set_pose`.

| Time | Who | Commit |
|---|---|---|
| 2-3 days | Lead, Opus consult | When yield and avoid pass 7/7 in two consecutive full runs |

### Phase 2: S5 parking

Finding: `drive_to` stops at ground truth < 0.25 m and waits for yaw, but turn-in-place needs an estimated distance < 0.15 m. Part of the stall may be the test, so end the case when settled (|v| < 0.02 m/s for 2 s).

Fix (lead): pre-align waypoint (40.4, -5.0) outside the pylons with `/target_heading` yaw 0 and turn-in-place; then creep on the bay axis at <= 0.15 m/s with lateral correction and IMU heading hold, stopping at 0.08 m; reverse in only if pre-align is blocked.

Pass: thresholds unchanged, 6/6 twice. Time: 1 day.

### Phase 3: S4 grasp logic

Re-run S4 and confirm that the only failures are the 2 stow-height cases. Stow height is deferred; leave the test as it is. Time: 1 hour.

### Phase 4: arena boundary keeping

Add a `boundary_polygon` parameter; reject rollouts and escape waypoints within 0.10 m of it. New `s7_boundary.py` forces detours to the edge (cone, mover, corner escape). Pass: the ground-truth footprint never leaves the polygon and the goal is reached. Needs the rulebook layout. 1 day.

### Phase 5: 3-minute continuous run

`s8_endurance.py` loops the S1c mixed course for at least 180 s, camera on, `fused`. Pass: no stop over 5 s, lateral error <= 0.47 m, end drift <= 3 %. Repeat as a real 3-minute run on the rover once Phase 0b hardware is up. Half a day.

### Phase 6: return-to-line and cone-in-lane

Add a return-to-line metric to `common._metrics`: lateral offset 2 m past the obstacle, pass <= 0.25 m. Cases: cone at the centre, cone offset 0.3 m, two staggered cones; clearance >= 0.07 m. Half a day.

### Phase 7: underpass

Blocked on the clearance spec (stowed height 0.615 m). Add an underpass model and an S1 case. The 2D LiDAR cannot see an overhead beam, so a low underpass needs a camera or geometric check (design item). Half a day after the decision.

### Phase 8: grasp while driving

The state machine stops at the object, grasps, stows and resumes. Add a course-lap case to S4. Pass: S4 grasp criteria and the goal reached. 1 day.

### Full mission

`s9_mission.py` drives the arena only through `task_state_machine_node`. Pass: stage events in order, no contact, S5 parking criteria, time under the rulebook limit. A planner `/reset_memory` service on teleport also fixes the S1 order sensitivity. Run twice, then commit and push, with CLAUDE.md and AGENTS.md identical.

## 3. Decisions for you

| Decision | Options | Recommendation |
|---|---|---|
| Stow height | 0.615 m vs 0.527 m limit | Deferred; S4 reports it as a known failure |
| Ramp angle | 12 deg vs 40 deg (rulebook) | Test 12, 20 and 30 deg; confirm the 40 deg figure first (doubtful for a 14.7 kg skid-steer) |
| Underpass clearance | unresolved | Rulebook number; if below 0.62 m, stow lower |
| Wheel radius | 0.075 vs 0.10 m | 0.10 m; measure the real wheel |
| Payload | unknown | Get mass and size from the organisers before Phase 8 |
| Servo model | MG996R vs DS3218 hybrid | DS3218 on shoulder and elbow |
| S3 cases | back-and-forth vs one-shot | One-shot for pass/fail; patrols as fault-based stress |
| Contract additions | /vo_speed, /battery_voltage, /target_heading | Add to CLAUDE.md/AGENTS.md section 3 |
| Battery voltage | new ESP32 ADC frame vs none | New MSG_ID, divider on the motor ESP32 |
| Phase 0 thresholds | 3/5 %, 0.05 m/s | As proposed |

## 4. Risks (competition-day impact, highest first)

1. Encoder-less distance wrong on the real floor; mitigate with k calibration and QR resets.
2. Pi overload drops the planner below 10 Hz.
3. Unknown venue mover speed, so the gap may be infeasible.
4. No voltage path, so late-run slowdown is missed.
5. Blind sides from the 160 deg FoV during detours.
6. Unresolved underpass and stow height.
7. DDS and clock faults hidden by the sim.
8. Sim yaw response (0.65) and friction may not transfer.

## 5. Not verifiable here

| Item | What is needed |
|---|---|
| Camera ground speed | The camera (not procured), the Pi, and a 20 m taped course |
| Motor k and tau | The rover at 3 speeds, at full and at sagged battery |
| CPU, RAM, thermal and latency budgets | The Pi 5 with a fan, real LiDAR, camera, IMU and ESP32s |
| Ramp traction | The built chassis at the true angle and mass |
| BNO085 drift over 3 min | The real IMU mounted near the motors |
| E-stop and watchdog | Bench test with the firmware |
| Rulebook numbers | Boundary, underpass height, mover behaviour, payload |

## 6. Decisions recorded from the user (2026-11-27) - these override earlier text

* **Functionality over speed.** Acceptance is "it works and is verified"; wall-clock estimates and Pi CPU/RAM budgets above are informational targets for monitoring, not pass/fail gates. A phase is done when its functional criteria pass.
* **Ramp.** Sweep the ramp angle from 12 deg up to 50 deg (12, 20, 30, 40, 50), following the rulebook. Note: at the sim ground friction of 0.9 a wheel slips above atan(0.9) = 42 deg whatever the motors can do, so 45-50 deg results measure friction and tipping, not drive torque; the real tyre friction must be measured.
* **Wheel radius.** Keep 0.10 m. It must become ONE value that the mech team can change (see the handover kit below).
* **Payload, servos, parts.** Payload mass and size cannot be obtained now. Total build budget is Rs 40,000, excluding the RPi 5, LiDAR, BNO085 and the controller board already owned; everything else must be bought, which takes time. Payload, servo model, camera and fan decisions are deferred until parts are bought. Nothing may be assumed beyond what is already owned.
* **Contract additions (lead decision).** Add `/vo_speed`, `/battery_voltage` and `/target_heading` to the topic table (done for `/target_heading`; the other two are committed with the Phase 0 code).
* **Battery voltage (lead decision).** A two-resistor divider into one Mega analog pin (A0, 10-bit ADC, 5 V reference), reported in a new UART frame (`0x03`, 5 Hz) on the same link. Part cost is negligible against the budget. The divider ratio lives in the geometry/hardware file.
* **Phase 0 thresholds (lead decision).** Unchanged: 3 % flat, 5 % ramp/slick/sag/dropout, 0.05 m/s mean speed error, zero speed within 0.5 s of a stop.
* **S3 case definitions (lead decision).** One-shot movers for pass/fail yield cases, avoid cases separate, back-and-forth patrols as a reported stress case.
* **Controller hardware.** BOTH ESP32 boards are replaced by ONE Arduino Mega 2560 (see Phase M).
* **Mech-team handover kit (Phase H).** The user wants to receive the mech team's numbers and deploy and test quickly. Geometry is currently set in four places (`rover.urdf.xacro`, `rover_params.yaml`, `simulated_esp32_bridge.py` parameters, planner `HALF_L`/`HALF_W` constants). Plan: one file `src/igvc_description/config/robot_geometry.yaml` (wheel radius, track width, chassis length/width/height, mass, LiDAR and camera mount offsets, battery divider ratio, motor k and tau) consumed by the URDF xacro, pose estimator, slip detector, planner footprint and the simulated bridge; `tests/test_geometry_consistency.py` (DONE: fails if the wheel radius or track width differ between the URDF, rover_params, Mega config.h, simulated bridge, slip detector and pose estimator, or if the planner footprint differs from wheelbase + 2 r by track + wheel width), `tools/handover/calibrate_wheel_radius.py` (drive a taped distance, solve radius and k), and a 10-minute smoke test that regenerates the sim and reruns S1, S5 and the ramp case with the new numbers.

### Phase M: one Arduino Mega 2560 replaces both ESP32 boards

Facts about the part (ATmega2560): 16 MHz AVR, 8 KB SRAM, 256 KB flash, 5 V logic, 54 digital pins (15 PWM), 16 analog inputs (10-bit), 4 hardware UARTs, I2C on pins 20/21. Consequences to verify on the bench, not assumed:
* **PWM.** Default `analogWrite` is 490/980 Hz; the 20 kHz target for the BTS7960 drivers needs timer register setup. The Servo library takes Timer5 (pins 44-46 lose `analogWrite`), so motor PWM pins must avoid them. Six motor channels plus five servos need a pin map.
* **Logic level.** The Mega is 5 V; the BNO085 breakout must be confirmed 5 V-tolerant on I2C, otherwise level-shift it.
* **IMU on the Mega.** The BNO085 library may not fit 8 KB SRAM alongside everything else. UNVERIFIED. Fallback: keep a small separate board for the IMU only.
* **One serial link.** The Pi sees one port. All frames share it (`0x01` EncoderState carrying the E-stop byte with zero ticks, `0x02` ArmFeedback, `0x20` IMU, new `0x03` battery voltage; `0x10` CmdVel and `0x11` ArmCmd going down). At 115200 baud that is about 11.5 kB/s; the existing frame sizes (29 B and 21 B plus the IMU frame from docs/esp32_protocol.md) fit with margin, to be computed and checked.
* **Safety.** The 500 ms `/cmd_vel` watchdog and the E-stop latch must be re-implemented and bench-tested on the Mega.

Tasks: (1) `serial_bridge_node.py`: a `single_port` mode (param `port`, default `/dev/ttyMEGA`) that demultiplexes by MSG_ID; the three-port mode stays for the old boards. (2) A pty-based software Mega emulator and a test that exercises every frame type through the real bridge, so the bridge is verified without hardware. (3) DONE, compiles: `firmware/mega_controller/` (PlatformIO, `megaatmega2560`; RAM 12 %, flash 7 %) merging motor, arm, IMU and battery; its frame layer is tested on the host against the bridge (`tests/test_mega_firmware_protocol.py`). No Arduino toolchain is installed on this machine, so the firmware CANNOT be compiled or run here; compile and bench verification need PlatformIO or arduino-cli (a download, to be approved) and the physical board. (4) Pin map and wiring doc. (5) Update `docs/esp32_protocol.md`, udev aliases (`/dev/ttyMEGA`), `bench.launch.py`, `test_bench_serial.py`. The three ESP32 firmware directories stay in the repo, marked deprecated, until the Mega firmware is verified on the bench.
