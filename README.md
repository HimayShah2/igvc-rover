# GUJCOST Robofest 6.0: IGVC Autonomous Rover

> **Picking this up? Start with [docs/DECISIONS.md](docs/DECISIONS.md)** (why the design is what it is, and how this team works). The old status docs ([HANDOVER](archive/2026-12-06/docs/HANDOVER.md), [COMPETITION_COVERAGE](archive/2026-12-06/docs/COMPETITION_COVERAGE.md), [PLAN_NEXT_PHASE](archive/2026-12-06/docs/PLAN_NEXT_PHASE.md)) are archived, last updated 2026-11-28.
>
> **Status (OLD: 2026-11-28, headless Gazebo only, NOT run on the real rover). These numbers are from before the encoder removal (2026-12-03/04), the 3-DOF arm, the no-arm PoC and the new benchmark maps. They are not the current state; re-run the suites before you quote them.** S1 navigation 12/12, S2 camera 23/23, S2c decision zone 7/7, S4b vision grasp 4/4, S5 parking 6/6, S12 grasp from driving 6/6, S9 full mission 2/2 (510 s and 517 s of 539 s). S3 moving obstacles 8/10, S4 arm 5/7, S7 boundary 2/3, S10 ramp sweep 5/10 (ramps up to 35 deg pass), S11 cone in lane 1/3. S2b sign actions 9/9 in 4 of 4 runs (2026-11-28, 752c319-beaffec) after two fixes: S2b stows the arm at the mission pose (the old side stow swung the red arm through the camera view and read as a near stop sign), and a GREEN light no longer ends a stop sign hold. S8 endurance has no result yet.
>
> **Status since 2026-12-04 (owner reports, NOT re-run in the 2026-12-06 doc audit; only the simulator and the host ran, nothing ran on the real rover).** The PoC is NOT done: the acceptance is the 6 PoC benchmark maps (`tools/validation/robust/poc_bench.py`), map 1 passes, maps 2 to 6 do not all pass yet. On maps 2 and 5 the rover holds before the crossing mover until the run times out (short patrols). The crossing-mover wait-and-dash was fixed in commit 7192818 (`igvc_planning/crossing_wait.py`: robust patrol estimate, never stops inside the band, no timeout handoff); the owner reports that S9 passes. A `movers_enabled` switch is PLANNED and does NOT exist yet. The tuning GUI (`tools/tuning/igvc_tuner`, 178 parameters) is new; see section 9.1.

This repository holds the ROS 2 stack, the microcontroller firmware, the Gazebo simulation and the test suites for a 6-wheel rocker-bogie rover for the GUJCOST Robofest 6.0 IGVC (senior category). The rover drives without GPS: LiDAR obstacle avoidance, camera signs, QR route selection (the QR code picks LEFT / RIGHT / STRAIGHT; it never corrects the pose), IMU heading, and an arm for the payload pick. **The PoC runs without the arm** (`arm_enabled` defaults to `false`; the arm code is kept). The real arm will be 3-DOF + gripper; the code drives the arm as 3-DOF (`arm_dof` 3), and the simulator URDF still has a wrist joint that is held fixed.

---

## 1. Hardware (what is really on the rover)

The source of truth is section 1 of [CLAUDE.md](CLAUDE.md) (= [AGENTS.md](AGENTS.md)) and [archive/2026-12-06/docs/SPEC_CONFLICTS.md](archive/2026-12-06/docs/SPEC_CONFLICTS.md). The original report specified other parts (Jetson, STM32, two ESP32s); those are NOT on the rover.

| Subsystem | Part on the rover | Notes |
| :--- | :--- | :--- |
| Compute | Raspberry Pi 5, 16 GB, aarch64 | **No GPU, no CUDA.** All vision on CPU (optional Hailo-8L NPU). |
| OS / middleware | Ubuntu 24.04.5 LTS, ROS 2 Jazzy | Python 3.12 (no `distutils`), `ament_python` / `ament_cmake`. |
| Low-level MCU | **One Arduino Mega 2560** (ATmega2560, USB serial `/dev/ttyMEGA`, 115200 baud) | Replaces both ESP32 boards (decision 2026-11-27). Drives the motors (open loop), the arm servos, the E-stop, the battery divider and (planned) the BNO085; it also reads the MTF-02P flow sensor on a UART. Firmware: [firmware/mega_controller](firmware/mega_controller). The retired ESP32 firmware is archived in [archive/esp32](archive/esp32) (not built, not maintained). |
| Drive motors | 6x Rhino IG32 planetary geared DC, 12 V, 60 RPM, 40 kg.cm (2026-12-01 quotation; `docs/INVENTORY_FINAL.md`) | **No encoders are fitted.** The drive is open loop: PWM duty = wheel speed / 0.628 m/s. Forward speed comes from the flow sensor fused with the IMU, with a motor model at low weight (section 3). (Older documents list RMCS-5030 motors with encoders: they are wrong.) |
| Motor drivers | **2x Rhino MD20Amp single-channel drivers (Robokits), one per side** (owner decision 2026-12-17; replaces the 6 BTS7960 modules, which are now spare) | Left driver: `PWM` pin 5, `DIR` pin 2. Right driver: `PWM` pin 6, `DIR` pin 7 (20 kHz on Timer3/Timer4). The 3 motors of a side are in parallel on that driver (22.5 A at max load against 20 A continuous: RISK). No separate 5 V logic buck. Hardware E-stop through the `SLP` pins (UNVERIFIED on the owner board). Board pinout NOT verified (exact page not found). |
| Heading sensor | BNO085 9-DOF IMU | **Sole heading authority.** Planned on the Mega I2C (pins 20/21, `0x4A`); `imu_source:=i2c` or `bno08x_driver` can read it on the Pi instead. 5 V I2C tolerance not yet checked. |
| Ground speed sensor | MicoAir MTF-02P optical flow + ToF (in the 2026-12-01 quotation) | On Mega USART1 through a 3.3 V to 5 V level shifter (MicoLink). The Mega forwards it as frame `0x04`; `serial_bridge_node` publishes `/vo_speed` only with `enable_flow_vo:=true` (default `false`). Baud, level shifting and axis signs are UNVERIFIED: nothing ran on a real sensor. |
| LiDAR | RPLiDAR C1 / M1 / R2, USB (`/dev/rplidar`) | Mounted with a 230 deg field of view (`lidar_fov_deg`); the obstacle clusters use 200 deg (`scan_fov_deg`). |
| Ultrasonic ranges (optional, NOT in the inventory, not bought) | 5 sensors on the top plate (front-left, front-right, rear-left, rear-right, rear), TRIG / ECHO on Mega pins 32 to 41 (consecutive TRIG, ECHO pairs; taken from the Pi-tested `config.h`) (`config.h`, `ULTRASONIC_ENABLE 1`) | Frame `0x05`, published as `/ultrasonic/{fl,fr,rl,rr,rear}` (`sensor_msgs/Range`). The part is not named in the repo; mount positions are ASSUMED. Used by `local_planner_node` (`ultrasonic_*`). Never ran on a real sensor. |
| Camera | **Hardware tested 2026-12-16:** two USB webcams mapped via `tools/60-igvc-cameras.rules`: **Owl Lite** (`0c45:6300`, `SN0001`) → `/dev/video_top`, **FINGERS 722** (`32e6:9221`, `20260109002`) → `/dev/video_down`. (RPi Camera Module 3 Wide is only a recommendation, not bought.) | Signs, traffic light, QR route codes, payload (top camera `/camera/image_raw`, `top_camera_usb:=true`); lane/tape (bottom camera `/camera_down/image_raw`, `down_camera:=true`). Both run via **`ros-jazzy-usb-cam`** (`pixel_format:=mjpeg2rgb`, **`640x360 rgb8 @ 15 Hz`**) for full 16:9 horizontal FOV on the Owl Lite (`v4l2_camera` 0.7.3 crashes on `MJPG` + `rgb8`, and `YUYV` falls back to 4:3 `640x480` cropping left/right FOV). `sensors.launch.py` explicitly sets `brightness` (`0` Owl Lite, `-16` FINGERS 722) because `usb_cam` defaults `brightness` to `50` and overexposes both cameras. Simulator cameras remain stubs (`640x360 px`, HFOV `1.229 rad`, ASSUMED). |
| Arm (PoC: not fitted) | 5x RKI-1248 servos, 50 Hz from the Mega. Real arm: 3-DOF (waist, shoulder, elbow) + gripper, no wrist. The simulator URDF has a wrist joint that the software holds fixed (`arm_dof` 3) | Separate 6-7.4 V buck rail. RKI-1248 stall torque 1.52 N m at 6 V (the old 1.10 N m was the MG996R). Link lengths of the real arm are pending (the code uses ASSUMED 0.15 / 0.14 / 0.08 m). |
| Kinematics | Rocker-bogie, 6-wheel skid steer | Wheel radius 0.090 m, track width 0.63 m, wheelbase 0.80 m, footprint 0.98 x 0.71 m, URDF mass about 14.7 kg. |

### 1.1 Hardware status: what is NOT verified

Nothing below has run on a real board. The firmware compiles (RAM 15.7 %, flash 7.6 %, 0 warnings, `pio run` 2026-12-06) and its byte protocol is tested against the Pi bridge in `tests/test_mega_firmware_protocol.py` and `tests/test_serial_bridge_single_port.py`.

- Mega pin map (still PROPOSED in the firmware).
- 20 kHz PWM on Timer3/Timer4; the 500 ms `/cmd_vel` watchdog; E-stop on pin 30; servo motion.
- BNO085 on 5 V I2C, and whether its library fits in 8 KB SRAM.
- Battery divider ratio (4.0 is a placeholder), grip-current scaling, TX frame skips. The AVR hardware watchdog is off.
- Real wheel-on-ramp friction (the simulator needs mu >= 0.81 for the 39 deg ramp), the open-loop speed constant (`V_FULL_DUTY_M_S`, 0.74 m/s), the skid-steer `icr_x` (0.04 m from the simulator).
- Camera pixel-to-size calibration for the gripper opening check.

---

## 2. Kinematics

### 2.1 Skid-steer drive (open loop)

With commanded $v$, $\omega$ and track width $W = 0.63$ m:

$$v_L = v - \frac{\omega W}{2}, \quad v_R = v + \frac{\omega W}{2}$$

The Mega sets each side's duty directly, with no speed feedback:

$$\text{duty}_{L,R} = \frac{v_{L,R}}{0.74\ \text{m/s}} \quad (\text{clamped to } [-1, 1])$$

The no-load wheel speed is 0.565 m/s (60 RPM x 2 pi x 0.09 m / 60); the Mega firmware scales it with `MOTOR_SPEED_GAIN` 1.31 to 0.74 m/s at 100 % duty. Load, battery voltage and slope change the real speed; that is why the pose estimator does not trust the command alone (section 3).

### 2.2 Heading law

Skid-steer wheels scrub sideways in a turn, so wheel speed difference gives a very bad heading. **The heading is always the BNO085 yaw.** Wheel speed (from any source) gives distance only.

---

## 3. Localization

`pose_estimator_node` (50 Hz) integrates

$$x_{k+1} = x_k + v\,\Delta t\cos\theta, \quad y_{k+1} = y_k + v\,\Delta t\sin\theta, \quad \theta = \theta_{\text{IMU}}$$

plus a skid-steer side-slip term: it integrates a point `icr_x` (0.04 m) ahead of `base_link`, which has no sideways speed.

### 3.1 Forward speed $v$: the `speed_source` parameter

| `speed_source` | What gives $v$ | Use |
| :--- | :--- | :--- |
| (`encoders`) | removed | **Not supported.** The node raises an error for it: the rover has no wheel encoders and `/encoder_state` ticks are always 0. |
| `fused` | `SpeedFusion`: motor model $v_{cmd}\cdot(V_{batt}/V_{nom})\cdot\text{turn}(\omega)$ with a first-order lag; scale corrected by `/vo_speed` behind quality, disagreement and health gates; zero-velocity update when the IMU says the rover stands still; $\cos(\text{pitch})$ correction on slopes | Real rover without a flow sensor. Needs `/vo_speed` from the camera (`use_camera_speed:=true`) to correct the model. |
| `flow` | `FlowImuFusion`: a 1-D Kalman filter over [v, accel bias]. Predict with the IMU forward acceleration (gravity removed with the IMU pitch); update with `/vo_speed` (chi-square gate, health state) and with the motor model at low weight | **Default** (launch files and node). Real rover with the MTF-02P flow sensor. Simulator: `sim_flow_sensor_node` starts by default (`sim_flow:=false` or `IGVC_SIM_FLOW=0` turns it off). On the real rover `/vo_speed` exists only with `enable_flow_vo:=true`; without it `flow` runs on the motor model + IMU only. |

Simulator results (commit a26a8d4, historical: it compared `flow` with the simulator's former `encoders` mode, now removed): S1 12/12 with `flow` (position error mean 0.111 m, max 0.208 m); S5 parking 4/6 with `flow`. Most of the `flow` error is the simulated +3 % flow scale error, which nothing corrects yet.

`/vo_speed` can also come from `visual_odometry_node` (camera ground speed, `use_camera_speed:=true`). It is off by default: in the simulator it was not better than the motor model. Run only ONE `/vo_speed` publisher at a time.

### 3.2 LiDAR landmark fix (QR codes are NOT a pose reset)

`checkpoint_correction_node` matches the LiDAR scan to static landmarks (`scan_match.py`) and publishes `/checkpoint_correction`; `pose_estimator_node` then sets $x$, $y$. The heading is NOT reset (it stays the IMU yaw). A fix is blocked while `/slip_ratio` reports slip. A fix gate (`fix_gate.py`, `scan_match_max_jump_m` and related) applies a big jump only after 3 agreeing fixes and in steps (guide section 11d); the scan plane must be level. The landmark map (`landmark_map.yaml`) is the ASSUMED simulator layout. QR codes only select the route (LEFT / RIGHT / STRAIGHT, `igvc_planning/qr_route.py`, used by `task_state_machine_node`); since 2026-12-03 they never correct the pose.

### 3.3 Slip ratio

`slip_detector_node` compares the wheel-side speed (the motor model: there are no encoders) with the ground speed from `/vo_speed`: $s = |v_{wheel} - v_{ground}| / (|v_{wheel}| + \epsilon)$, published on `/slip_ratio`.

### 3.4 Occupancy grid

`occupancy_grid_mapping_node` (log-odds grid, 5 cm cells) is in the launch file. The scan matcher and the A* return-to-home described in the original report are **not verified** by any test suite.

---

## 4. Local planner (rollout planner)

`local_planner_node` is a sample-and-score rollout planner (Dynamic-Window / Nav2-DWB family). It replaced the Artificial Potential Field planner on 2026-11-26; APF trapped in local minima and ignored the footprint. Details: [CLAUDE.md](CLAUDE.md) section 4C.

Every 0.1 s it:
1. Keeps LiDAR obstacles in a world-frame memory for the whole run (`obstacle_memory_s` default 1e9; a point goes only when the LiDAR sees its spot empty, or on a pose jump), because the LiDAR sees only 230 deg (the obstacle clusters use 200 deg). Ultrasonic points (`/ultrasonic/*`) join the memory for 2 s (`ultrasonic_mem_s`).
2. Rolls out constant $(v, \omega)$ arcs over 3 s ($v \le 0.6$ m/s, $|\omega| \le 1.4$ rad/s).
3. Rejects arcs whose swept 0.98 x 0.71 m footprint comes within 0.07 m of an obstacle or cannot stop in time.
4. Scores goal progress, end heading, clearance, speed and steering change.
5. Uses an escape waypoint when stuck for 6 s, and a latched detour when the straight corridor to the goal is blocked.
6. Optional `boundary_polygon` keeps the footprint inside a fence; optional lane cue (`/lane_offset_v2`, `lane_end_cost`) pulls the rover back to the lane centre after a dodge.

Speed caps come from `/speed_limit` (signs), final headings from `/target_heading` (parking). More behaviour, each with its parameters and how to tune it in [docs/REAL_ROVER_TUNING_GUIDE.md](docs/REAL_ROVER_TUNING_GUIDE.md) section 11:
- Speed caps inside the planner: lateral acceleration (`max_lat_accel` 0.25 m/s^2), turn rate (`turn_cap_*`, also while evading) and parking (`parking_v_cap`).
- Bridge staging (`narrow_zones`, `narrow_stage_*`): turn, measure and centre on flat ground before a ramp, then the narrow line tracker with a guard and back-off.
- Reverse-commit (`rev_commit_*`): reverse straight when the nose is blocked, then pass on one side.
- Tape points are recorded only while the rover is level (`tape_tilt_*`). Sensor-use counters are logged every 30 s (`sensor_use_log_s`).
- `movers_enabled` (default `true` on the rover since 2026-12-23; `false` in `simulation.launch.py`): moving-obstacle logic (`dynamic_obstacle_node`, mover rules in the planner and the state machine). `false` = off.
- `/estop` True (hardware button via `serial_bridge_node`, or software) makes the planner publish zero `/cmd_vel` and the state machine pause.
All of this ran only in the simulator and in unit tests.

---

## 5. Arm and payload

### 5.1 Inverse kinematics

The PoC runs without the arm (`arm_enabled:=false`). The `/solve_ik` service (`arm_ik_solver_node`, `igvc_control`) has two modes. **`arm_dof` 3 is the default** (`robot_geometry.yaml`): waist, shoulder and elbow are solved, and the gripper is fixed on the forearm at `arm_wrist_fixed` (-1.0472 rad), so only the grasp position is solved and the request's pitch `phi` only chooses between the two elbow solutions. The older 4-DOF closed form below is kept for `arm_dof:=4` and matches the simulator URDF with its wrist joint. Link lengths (ASSUMED until the real arm is measured; `robot_geometry.yaml`): waist-to-shoulder height $h_0 = 0.12$ m (`arm_waist_z` 0.04 + `arm_shoulder_z` 0.08), upper arm $L_1 = 0.15$ m, forearm $L_2 = 0.14$ m, wrist-to-grasp-centre $L_3 = 0.08$ m. For a target $(X, Y, Z)$ and approach pitch $\phi$ (4-DOF form):

$$\theta_1 = \text{atan2}(Y, X), \quad r_w = \sqrt{X^2+Y^2} - L_3\cos\phi, \quad z_w = Z - h_0 - L_3\sin\phi$$

$$D = \frac{r_w^2 + z_w^2 - L_1^2 - L_2^2}{2L_1L_2}, \quad \theta_3 = \text{atan2}(-\sqrt{1-D^2}, D)$$

$$\theta_2 = \text{atan2}(z_w, r_w) - \text{atan2}(L_2\sin\theta_3, L_1 + L_2\cos\theta_3), \quad \theta_4 = \phi - \theta_2 - \theta_3$$

$|D| > 1$ = out of reach. The waist is limited to +-1.57 rad.

### 5.2 Payload pick and place (fixed-pose waypoint grab)

The arm is always partly in the fixed camera's view. `igvc_perception/arm_view.py` predicts the arm mask in the image from the arm forward kinematics and `/arm_feedback`, and the payload detector masks the rover's own body, so the camera knows when the payload is hidden by the arm.

- The arm stows at start with the **gripper closed** (open fingers swing into the camera view; this caused the S2 regression fixed in 6db845a).
- `PAYLOAD_GRASP` (default `grasp_mode` `waypoint`): FIND -> APPROACH and SETTLE (camera gives the bearing, LiDAR gives the range) -> fixed joint poses from the nominal spot, sent as waypoints to the Mega, which ramps the joints and reports its position estimate on `/arm_feedback` -> REACH, CLOSE, LIFT, TRANSIT, PLACE, RELEASE, STOW.
- Every object is picked and placed in its own payload-area slot on the deck (`payload_slots_xy`, ASSUMED (0.04, +-0.17) m in `arm_base_link`). After each pick the rover backs up and re-finds the next object. One re-grip per object (`regrip_max`).
- Payload-area rim (ASSUMED, owner-planned, not built): 3 cm walls, 1.5 cm front lip, `robot_geometry.yaml` `deck_rim_*`, URDF arg `with_rim`.
- Only a real failure aborts a pick (low grip current, slip, payload gone); the mission then continues.
- Open item (2026-12-24): the second object is not re-found after the first pick. The competition-map run carried 1 of 2 objects.

Full rules: [CLAUDE.md](CLAUDE.md) section 4D.

Full rules: [CLAUDE.md](CLAUDE.md) section 4D.

---

## 6. Pi <-> Mega serial protocol

One USB serial link, `/dev/ttyMEGA`, 115200 baud. `serial_bridge_node` opens that one port. Full byte layout: [docs/mega_protocol.md](docs/mega_protocol.md) section 4.

```text
[0xAA] [MSG_ID] [LEN] [PAYLOAD: LEN bytes, little-endian] [CHECKSUM = MSG_ID ^ LEN ^ PAYLOAD...]
```

| ID | Direction | Name | Payload |
| :--- | :--- | :--- | :--- |
| `0x01` | Mega -> Pi | EncoderState | `int32 ticks[6]` (all 0: no encoders), `uint32 seq`, `uint8 estop` |
| `0x02` | Mega -> Pi | ArmFeedback v2 (20 Hz) | 34 B: `float32 joints[4]` (ramp ESTIMATE), `uint8 gripper`, `float32 current`, `uint16 gripper_us`, `uint16 adc_raw`, `uint16 adc_zero`, `uint8 flags`, `uint8 queue_pending`, `uint8 waypoints_reached`, `uint32 mega_ms`; 21 B v1 still accepted |
| `0x03` | Mega -> Pi | Battery voltage | `float32` V, about 5 Hz (published on `/battery_voltage`) |
| `0x04` | Mega -> Pi | Flow sample (MTF-02P) | 12 bytes `<IhhBBBB`, at most 25 Hz (`/vo_speed` only with `enable_flow_vo:=true`) |
| `0x10` | Pi -> Mega | CmdVel | `float32 linear_x`, `float32 angular_z` |
| `0x05` | Mega -> Pi | Ultrasonic (5 sensors) | `uint16 range_mm[5]`, about 6 Hz |
| `0x11` | Pi -> Mega | ArmCmd (one waypoint per new pose) | `float32 angles[4]`, `uint8 gripper`; repeated at 5 Hz, sent only with `arm_enabled:=true` |
| `0x13` | Pi -> Mega | ArmConfig | `uint16 rate_mrad_s[4]`, `uint16 grip_rate_us_s`, `uint8 grip_backoff_us`, `uint8 grip_stall_ca`, `uint8 grip_dwell_10ms`; after each Mega boot and every 5 s |
| `0x12` | Pi -> Mega | SoftEstop | `uint8` 1 = latch, 0 = clear; sent on change and at 2 Hz |
| `0x20` | Mega -> Pi | IMUData | quaternion, gyro, accel; not sent when the IMU is silent > 100 ms |

**Watchdog:** if no valid `0x10` frame arrives for 500 ms, the Mega sets all motor PWM to 0. The E-stop (pin 30, normally closed to GND, or a `0x12` latch) freezes the arm and zeroes the motors; it clears only on a `0` frame while the pin is healthy.

---

## 7. Repository layout and topics

```text
igvc-rover-master/
├── src/
│   ├── igvc_msgs/          # Custom interfaces (EncoderState, ArmCommand, ObstacleList, QRDetection, ...)
│   ├── igvc_bringup/       # rover_bringup / sensors / teleop launch files, params, web dashboard
│   ├── igvc_description/   # URDF/Xacro of the chassis and the arm
│   ├── igvc_localization/  # pose estimator (flow/fused), slip detector, LiDAR landmark fix, occupancy grid
│   ├── igvc_perception/    # camera_node (OpenCV sign / light detector, QR route codes, payload, arm mask), lane estimator (top or down camera), LiDAR clustering, VO
│   ├── igvc_planning/      # rollout local planner, dynamic obstacles, task state machine, grasp plan
│   ├── igvc_control/       # serial bridge (single Mega port), IK service
│   ├── igvc_simulation/    # Gazebo Harmonic arena, simulated Mega bridge, sim flow sensor
│   ├── bno08x_ros2_driver/ # Optional Pi-side BNO085 driver
│   └── sllidar_ros2/       # RPLiDAR driver
├── firmware/
│   ├── mega_controller/    # ACTIVE: PlatformIO firmware for the Arduino Mega 2560
│   └── (ESP32 firmware archived in archive/esp32/)
├── tools/
│   ├── validation/         # validate_workspace.py, signs/eval_datasets.py (sign detector on road-sign photos), robust/ Gazebo suites (s0-s14, poc_bench, loc_drift, vo_probe, ...)
│   ├── tuning/             # igvc_tuner (PyQt5 tuning GUI), keyboard tuners (arm jogger, IK tuner)
│   ├── calibration/        # motor_calibration.py (floor test, moves the rover), camera_intrinsics.py / camera_mount.py (checkerboard), make_checkerboard.py
│   ├── sim/                # PoC benchmark maps (poc_maps.py), S9 variant builder
│   ├── bringup/            # bench.launch.py (drivers only), calibration notes, bag recorder
│   ├── 99-igvc-rover.rules # udev rules (/dev/ttyMEGA, /dev/rplidar)
│   └── setup_udev_rules.sh
├── tests/                  # pytest unit tests
└── docs/                   # DECISIONS, architecture, protocol, wiring, BOM, tuning guide, bringup/ (setup, startup, TUNING_GUI)
```

### Topics

The frozen contract with publishers and subscribers is [CLAUDE.md](CLAUDE.md) section 3.

| Topic | Type | Purpose |
| :--- | :--- | :--- |
| `/encoder_state` | `igvc_msgs/EncoderState` | Seq and E-stop state; the tick fields are always 0 (no wheel encoders) |
| `/imu/data` | `sensor_msgs/Imu` | BNO085 orientation and rates, 100 Hz |
| `/scan` | `sensor_msgs/LaserScan` | RPLiDAR, 10 Hz |
| `/camera/image_raw` | `sensor_msgs/Image` | Top camera frames (signs, light, QR) |
| `/camera_down/image_raw` | `sensor_msgs/Image` | Down camera frames (lane / tape / zone edge), only with `down_camera:=true` |
| `/camera/image_annotated/compressed` | `sensor_msgs/CompressedImage` | JPEG copy of the annotated top image (detector boxes) for Wi-Fi; `/camera_down/image_raw/compressed` is the JPEG copy of the down image |
| `/ultrasonic/{fl,fr,rl,rr,rear}` | `sensor_msgs/Range` | Ultrasonic ranges from Mega frame `0x05` (optional sensors) |
| `/pose`, `/odometry/filtered_own` | `PoseStamped`, `Odometry` | Fused pose, 50 Hz |
| `/vo_speed` | `geometry_msgs/Vector3Stamped` | Ground speed from the flow sensor (`enable_flow_vo:=true`) / sim flow (default on in the sim) / camera VO |
| `/battery_voltage` | `std_msgs/Float32` | Mega frame `0x03`, for the motor model |
| `/cmd_vel` | `geometry_msgs/Twist` | Planner output |
| `/cmd_vel_plant` | `geometry_msgs/Twist` | Opt-in simulated motor plant (`IGVC_SIM_PLANT_RELAY=1`) |
| `/obstacle_list`, `/dynamic_obstacles` | `igvc_msgs/ObstacleList` | LiDAR clusters, moving obstacles |
| `/target_waypoint`, `/target_heading` | `PoseStamped`, `Vector3` | Goal and final heading |
| `/speed_limit` | `std_msgs/Float32` | Sign speed cap |
| `/lane_offset`, `/lane_offset_v2` | `geometry_msgs/Vector3` | Lane cue (offset, heading error, confidence): `/lane_offset` from `camera_node` (only when it does the lane), `/lane_offset_v2` from `lane_estimator_node` (planner default) |
| `/lane_tape_points` | `sensor_msgs/PointCloud2` | Tape boundary points in `base_link` for the planner tape map |
| `/qr_detection`, `/checkpoint_correction` | `igvc_msgs` | QR route code (route choice only); LiDAR landmark position fix |
| `/slip_ratio` | `igvc_msgs/SlipRatio` | Traction metric |
| `/arm_cmd`, `/arm_feedback` | `igvc_msgs` | Arm targets and measured joints / grip current |
| `/payload_target`, `/planner_pause` | `PointStamped`, `Bool` | Payload position, vision grasp drives `/cmd_vel` |
| `/estop` | `std_msgs/Bool` | E-stop latch: software, and the Mega hardware pin through `serial_bridge_node` (latched if either source is latched) |

---

## 8. Build and run

### 8.1 Build

```bash
source /opt/ros/jazzy/setup.bash
cd igvc-rover-master          # repository root
colcon build --symlink-install           # one package: --packages-up-to <pkg> (not --packages-select alone)
source install/setup.bash
```

### 8.2 Flash the Mega

```bash
cd firmware/mega_controller && pio run -t upload
```

Install the udev rules once (`/dev/ttyMEGA`, `/dev/rplidar`):

```bash
sudo bash tools/setup_udev_rules.sh
```

### 8.3 Real rover

The launch and node default `speed_source` is `flow` (the rover has no encoders; `encoders` raises an error). Start it with:

```bash
ros2 launch igvc_bringup rover_bringup.launch.py
```

Arguments (`ros2 launch igvc_bringup rover_bringup.launch.py --show-args`, 2026-12-06): `speed_source` (`flow` default, or `fused`), `arm_enabled` (default `false`), `movers_enabled` (default `true`), `down_camera` (default `false`: second USB webcam pointed at the ground; `lane_enabled` is a separate argument, default `false`, so the lane is not used now), `down_camera_device` (default `/dev/video_down`), `imu_source` (`serial` default / `bno08x_driver` / `i2c`), `use_battery_voltage` (default `false` until the divider is measured), `use_camera_speed` (default `false`), `params_file`, `checkpoint_file` (passed on, but the QR pose correction is gone: unused). The included `sensors.launch.py` adds `use_sim_time` (false), `enable_lidar` (true), `enable_camera_driver` (false), `compress_camera` (**true**: publishes the JPEG topic `/camera/image_annotated/compressed`, needs `ros-jazzy-image-transport` and `ros-jazzy-compressed-image-transport`) and `camera_jpeg_quality` (80). Node parameters such as `route_file`, `require_route` (default `false` on master: with no route the state machine drives the built-in SIMULATOR course; the `real-rover` branch sets it true, so there no route gives an ERROR and IDLE), `scan_match_enabled` (default true on master) and `enable_flow_vo` are put in a copy of `rover_params.yaml` (`params_file:=<copy>`). The flow sensor publishes `/vo_speed` only after `enable_flow_vo: true` is set for `serial_bridge_node` (default `false`); until then `flow` runs on the motor model + IMU. Nothing here has run on the real rover.

### 8.4 Simulator

```bash
ros2 launch igvc_simulation simulation.launch.py
```

`simulation.launch.py` arguments (`--show-args`, 2026-12-08): `movers_enabled` (false), `arm_enabled` (false; with false the arm links are removed from the simulated and RViz model through the xacro argument `with_arm`), `down_camera` (**true** here: the model gets `camera_down_link`), `compress_camera`, `camera_jpeg_quality`, `gui` (true), `sim_flow`, `use_camera_speed`, `start_stack`, `world_file`, `rviz`.

The simulated flow sensor is ON by default (`sim_flow:=false` or `IGVC_SIM_FLOW=0` turns it off). `IGVC_SIM_PLANT_RELAY=1` adds the battery/slip motor plant. `arm_enabled` defaults to `false` here too. `compress_camera` defaults to `false` here (the JPEG topic is off in the simulator; `compress_camera:=true` turns it on).

---

## 9. Tests

```bash
python3 tools/validation/validate_workspace.py   # static rules; zero errors before every commit
python3 -m pytest tests                          # unit tests (source the workspace first)
# the summary must say `N passed` with N > 0; an empty run is not a pass (docs/COMMANDS.md section 3, also the check_test_results.py checker for colcon test)
```

Gazebo suites are in [tools/validation/robust](tools/validation/robust/README.md): S0 conformance, S1 navigation, S1b/S1c lane following, S2 camera, S2b sign actions, S2c decision zone, S3 moving obstacles, S4/S4b arm and vision grasp, S5 parking, S6 E-stop/watchdog, S7 boundary, S8 endurance, S9 full mission, S10 ramp sweep, S11 lane return (cone in the lane), S12 grasp from driving, S13 LiDAR landmark fix, S14 curved lane + movers, `poc_bench.py` (the 6 PoC maps), plus `loc_drift`, `data_path`, `vo_probe`, `odo_fused` and `flow_calib`. Do not rely on `--help`: for example `s9_envs.py` treats it as an env name and tries to run every env. Read the docstring at the top of a script first. Run **one suite at a time** (they share Gazebo):

```bash
flock /tmp/gz.lock python3 tools/validation/robust/s1_navigation.py   # any one lock file, used by every caller; poc_bench.py and s9_batch.py lock /tmp/claude-1000/gz.lock themselves
```

The older `stage_*.py` and `verify_*_suite.py` scripts from the original report are archived in `archive/2026-12-06/tools/validation/`.

### 9.1 Tuning and dashboard

The tuning GUI (`tools/tuning/igvc_tuner`, guide: [docs/bringup/TUNING_GUI.md](docs/bringup/TUNING_GUI.md), values explained in [docs/bringup/TUNING_PARAMETERS.md](docs/bringup/TUNING_PARAMETERS.md)) sets 324 node parameters live with a help panel for each, edits the geometry and sensor mounts, shows live LiDAR / map / velocity / topic / camera views (the camera view prefers the JPEG topic `/camera/image_annotated/compressed`), runs the calibration scripts, starts and stops launch files, keeps profiles, and has an E-STOP button. Tested on a PC against the simulator; NOT tested on the real rover, over a real network or `ssh -X`. `python3 tools/tuning/tuner_menu.py` opens it (choice 1) and the keyboard tuners. The menu lists the arm jogger and the IK tuner (the motor PID tuner is removed: no wheel encoders; the APF tuner is archived: APF is retired). `ros2 run igvc_bringup dashboard_node` serves a web console on port 8080 (no launch file starts it; its APF sliders write keys that no node reads); its PID and APF tabs are historical too.

---

## 10. License and maintainers

- **Author & Maintainer**: Himay Shah (Nirma University)
- **License**: MIT License
