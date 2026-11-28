# GUJCOST Robofest 6.0: IGVC Autonomous Rover

> **Picking this up? Start with [docs/HANDOVER.md](docs/HANDOVER.md)** (current status of every stage, how to run the tests, known problems, next steps), **[docs/COMPETITION_COVERAGE.md](docs/COMPETITION_COVERAGE.md)** (honest status per competition task: done, left, how to continue, hardware bring-up order) and **[docs/DECISIONS.md](docs/DECISIONS.md)** (why the design is what it is, and how this team works).
>
> **Status (2026-11-28, headless Gazebo only, NOT run on the real rover):** S1 navigation 12/12, S2 camera 23/23, S2c decision zone 7/7, S4b vision grasp 4/4, S5 parking 6/6, S12 grasp from driving 6/6, S9 full mission 2/2 (510 s and 517 s of 539 s). S3 moving obstacles 8/10, S4 arm 5/7, S7 boundary 2/3, S10 ramp sweep 5/10 (ramps up to 35 deg pass), S11 cone in lane 1/3. S2b sign actions 9/9 in 4 of 4 runs (2026-11-28, 752c319-beaffec) after two fixes: S2b stows the arm at the mission pose (the old side stow swung the red arm through the camera view and read as a near stop sign), and a GREEN light no longer ends a stop sign hold. S8 endurance has no result yet.

This repository holds the ROS 2 stack, the microcontroller firmware, the Gazebo simulation and the test suites for a 6-wheel rocker-bogie rover for the GUJCOST Robofest 6.0 IGVC (senior category). The rover drives without GPS: LiDAR obstacle avoidance, camera signs and QR checkpoints, IMU heading, and a 4-DOF arm for the payload pick.

---

## 1. Hardware (what is really on the rover)

The source of truth is section 1 of [CLAUDE.md](CLAUDE.md) (= [AGENTS.md](AGENTS.md)) and [docs/SPEC_CONFLICTS.md](docs/SPEC_CONFLICTS.md). The original report specified other parts (Jetson, STM32, two ESP32s); those are NOT on the rover.

| Subsystem | Part on the rover | Notes |
| :--- | :--- | :--- |
| Compute | Raspberry Pi 5, 16 GB, aarch64 | **No GPU, no CUDA.** All vision on CPU (optional Hailo-8L NPU). |
| OS / middleware | Ubuntu 24.04.5 LTS, ROS 2 Jazzy | Python 3.12 (no `distutils`), `ament_python` / `ament_cmake`. |
| Low-level MCU | **One Arduino Mega 2560** (ATmega2560, USB serial `/dev/ttyMEGA`, 115200 baud) | Replaces both ESP32 boards (decision 2026-11-27). Drives the motors, the 5 servos, the E-stop, the battery divider and (planned) the BNO085. Firmware: [firmware/mega_controller](firmware/mega_controller). The `firmware/esp32_*` folders are **retired** and kept only for reference. |
| Drive motors | 6x RMCS-5030 planetary geared DC, 12 V, 60 RPM | **No encoders are fitted.** The drive is open loop: PWM duty = wheel speed / 0.628 m/s. Forward speed comes from a motor model and/or a flow sensor (section 3). |
| Motor drivers | 3x BTS7960 | One PWM pair per side, fanned out to the three wheels of that side. 20 kHz target on Timer3/Timer4. |
| Heading sensor | BNO085 9-DOF IMU | **Sole heading authority.** Planned on the Mega I2C (pins 20/21, `0x4A`); `imu_source:=i2c` or `bno08x_driver` can read it on the Pi instead. 5 V I2C tolerance not yet checked. |
| Ground speed sensor | MicoAir MTF-02P optical flow + ToF (**under evaluation, not bought**) | Feeds `/vo_speed`. Hard to source; the team is still looking. The UART driver is not written (needs the datasheet). |
| LiDAR | RPLiDAR C1 / M1 / R2, USB (`/dev/rplidar`) | Mounted with a 160 deg usable field of view. |
| Camera | RPi Camera Module 3 Wide (to be procured) | 102 deg FoV, CSI-2. Signs, QR checkpoints, lane cue, payload. |
| Arm | 5x MG996R (4-DOF arm + 3-finger gripper), 50 Hz from the Mega | Separate 5-6 V buck rail. Servo torque limit 1.10 N m. |
| Kinematics | Rocker-bogie, 6-wheel skid steer | Wheel radius 0.100 m, wheel separation 0.653 m, footprint 0.954 x 0.733 m, URDF mass about 14.7 kg. |

### 1.1 Hardware status: what is NOT verified

Nothing below has run on a real board. The firmware compiles (about 12 % RAM, 7 % flash) and its byte protocol is tested against the Pi bridge in `tests/test_mega_firmware_protocol.py` and `tests/test_serial_bridge_single_port.py`.

- Mega pin map (still PROPOSED in the firmware).
- 20 kHz PWM on Timer3/Timer4; the 500 ms `/cmd_vel` watchdog; E-stop on pin 30; servo motion.
- BNO085 on 5 V I2C, and whether its library fits in 8 KB SRAM.
- Battery divider ratio (4.0 is a placeholder), grip-current scaling, TX frame skips. The AVR hardware watchdog is off.
- Real wheel-on-ramp friction (the simulator needs mu >= 0.81 for the 39 deg ramp), the open-loop speed constant 0.628 m/s, the skid-steer `icr_x` (0.04 m from the simulator).
- Camera pixel-to-size calibration for the gripper opening check.

---

## 2. Kinematics

### 2.1 Skid-steer drive (open loop)

With commanded $v$, $\omega$ and wheel separation $W = 0.653$ m:

$$v_L = v - \frac{\omega W}{2}, \quad v_R = v + \frac{\omega W}{2}$$

The Mega sets each side's duty directly, with no speed feedback:

$$\text{duty}_{L,R} = \frac{v_{L,R}}{0.628\ \text{m/s}} \quad (\text{clamped to } [-1, 1])$$

0.628 m/s is the no-load wheel speed (60 RPM x 2 pi x 0.10 m / 60). Load, battery voltage and slope change the real speed; that is why the pose estimator does not trust the command alone (section 3).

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
| `encoders` | `/encoder_state` ticks | **Code default and simulator default.** The real rover has no encoders, so the Mega sends ticks = 0. Do not use it on the real rover. |
| `fused` | `SpeedFusion`: motor model $v_{cmd}\cdot(V_{batt}/V_{nom})\cdot\text{turn}(\omega)$ with a first-order lag; scale corrected by `/vo_speed` behind quality, disagreement and health gates; zero-velocity update when the IMU says the rover stands still; $\cos(\text{pitch})$ correction on slopes | Real rover without a flow sensor. |
| `flow` | `FlowImuFusion`: a 1-D Kalman filter over [v, accel bias]. Predict with the IMU forward acceleration (gravity removed with the IMU pitch); update with `/vo_speed` (chi-square gate, health state) and with the motor model at low weight | Real rover with the MTF-02P flow sensor. Simulator: `IGVC_SIM_FLOW=1` starts `sim_flow_sensor_node`. |

Simulator results (commit a26a8d4): S1 12/12 with `flow` (position error mean 0.111 m, max 0.208 m) vs `encoders` (0.026 / 0.091 m); S5 parking 4/6 with `flow` vs 6/6 with `encoders`. Most of the `flow` error is the simulated +3 % flow scale error, which nothing corrects yet.

`/vo_speed` can also come from `visual_odometry_node` (camera ground speed, `use_camera_speed:=true`). It is off by default: in the simulator it was not better than the motor model.

### 3.2 QR checkpoint reset

When the camera decodes checkpoint $i$ (`/qr_detection` -> `checkpoint_correction_node`): $x \leftarrow x_{\text{tag},i}$, $y \leftarrow y_{\text{tag},i}$. The heading is NOT reset. A reset is blocked while `/slip_ratio` reports slip.

### 3.3 Slip ratio

`slip_detector_node` compares the wheel-side speed (the motor model, `wheel_source:='model'`; or encoders if fitted) with the IMU speed: $s = |v_{wheel} - v_{imu}| / (v_{wheel} + \epsilon)$, published on `/slip_ratio`.

### 3.4 Occupancy grid

`occupancy_grid_mapping_node` (log-odds grid, 5 cm cells) is in the launch file. The scan matcher and the A* return-to-home described in the original report are **not verified** by any test suite.

---

## 4. Local planner (rollout planner)

`local_planner_node` is a sample-and-score rollout planner (Dynamic-Window / Nav2-DWB family). It replaced the Artificial Potential Field planner on 2026-11-26; APF trapped in local minima and ignored the footprint. Details: [CLAUDE.md](CLAUDE.md) section 4C.

Every 0.1 s it:
1. Keeps LiDAR obstacles in a world-frame memory (30 s), because the LiDAR sees only 160 deg.
2. Rolls out constant $(v, \omega)$ arcs over 3 s ($v \le 0.6$ m/s, $|\omega| \le 1.4$ rad/s).
3. Rejects arcs whose swept 0.954 x 0.733 m footprint comes within 0.07 m of an obstacle or cannot stop in time.
4. Scores goal progress, end heading, clearance, speed and steering change.
5. Uses an escape waypoint when stuck for 6 s, and a latched detour when the straight corridor to the goal is blocked.
6. Optional `boundary_polygon` keeps the footprint inside a fence; optional lane cue (`/lane_offset_v2`, `lane_end_cost`) pulls the rover back to the lane centre after a dodge.

Speed caps come from `/speed_limit` (signs), final headings from `/target_heading` (parking).

---

## 5. Arm and payload

### 5.1 Inverse kinematics

Analytical 4-DOF solver (`/solve_ik` service, `igvc_control`). Link lengths: waist height $h_0 = 0.12$ m, $L_1 = 0.12$ m, $L_2 = 0.15$ m, $L_3 = 0.10$ m. For a target $(X, Y, Z)$ and approach pitch $\phi$:

$$\theta_1 = \text{atan2}(Y, X), \quad r_w = \sqrt{X^2+Y^2} - L_3\cos\phi, \quad z_w = Z - h_0 - L_3\sin\phi$$

$$D = \frac{r_w^2 + z_w^2 - L_1^2 - L_2^2}{2L_1L_2}, \quad \theta_3 = \text{atan2}(-\sqrt{1-D^2}, D)$$

$$\theta_2 = \text{atan2}(z_w, r_w) - \text{atan2}(L_2\sin\theta_3, L_1 + L_2\cos\theta_3), \quad \theta_4 = \phi - \theta_2 - \theta_3$$

$|D| > 1$ = out of reach. The waist is limited to +-1.57 rad.

### 5.2 One-shot pick and place

The arm is always partly in the fixed camera's view. `igvc_perception/arm_view.py` predicts the arm mask in the image from the arm forward kinematics and `/arm_feedback`, so the camera knows when the payload is hidden by the arm.

- The arm stows at start with the **gripper closed** (open fingers swing into the camera view; this caused the S2 regression fixed in 6db845a).
- `PAYLOAD_GRASP`: FIND -> APPROACH (one continuous move, payload tracked in the odom frame) -> SETTLE -> IK -> REACH (pre-grasp, reach, close, lift, carry to the holding area, release, fold, stow).
- Holding area (ASSUMED): x 0.03, y 0.16 m in `arm_base_link`, beside the arm on the deck. No rim exists yet.
- Only a real failure aborts the pick (low grip current, stalled arm, payload gone); the mission then continues.

Full rules: [CLAUDE.md](CLAUDE.md) section 4D.

---

## 6. Pi <-> Mega serial protocol

One USB serial link, `/dev/ttyMEGA`, 115200 baud. `serial_bridge_node` runs with `single_port:=true`. Full byte layout: [docs/esp32_protocol.md](docs/esp32_protocol.md) section 4 (the file name is historical).

```text
[0xAA] [MSG_ID] [LEN] [PAYLOAD: LEN bytes, little-endian] [CHECKSUM = MSG_ID ^ LEN ^ PAYLOAD...]
```

| ID | Direction | Name | Payload |
| :--- | :--- | :--- | :--- |
| `0x01` | Mega -> Pi | EncoderState | `uint32 seq`, `int32 ticks[6]` (all 0: no encoders), `uint8 estop` |
| `0x02` | Mega -> Pi | ArmFeedback | `float32 joints[4]`, `uint8 gripper`, `float32 current` |
| `0x03` | Mega -> Pi | Battery voltage | `float32` V, about 5 Hz (published on `/battery_voltage`) |
| `0x10` | Pi -> Mega | CmdVel | `float32 linear_x`, `float32 angular_z` |
| `0x11` | Pi -> Mega | ArmCmd | `float32 angles[4]`, `uint8 gripper` |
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
│   ├── igvc_localization/  # pose estimator (encoders/fused/flow), slip detector, QR reset, occupancy grid
│   ├── igvc_perception/    # camera_node (signs, QR, payload, arm mask), lane estimator, LiDAR clustering, VO
│   ├── igvc_planning/      # rollout local planner, dynamic obstacles, task state machine, grasp plan
│   ├── igvc_control/       # serial bridge (single Mega port), IK service
│   ├── igvc_simulation/    # Gazebo Harmonic arena, simulated Mega bridge, sim flow sensor
│   ├── bno08x_ros2_driver/ # Optional Pi-side BNO085 driver
│   └── sllidar_ros2/       # RPLiDAR driver
├── firmware/
│   ├── mega_controller/    # ACTIVE: PlatformIO firmware for the Arduino Mega 2560
│   └── esp32_*/            # RETIRED (motor, arm, IMU bridge); reference only
├── tools/
│   ├── validation/         # validate_workspace.py, robust/ Gazebo suites (s0-s12, loc_drift, vo_probe, ...)
│   ├── tuning/             # keyboard tuners (arm jogger, IK tuner; the PID and APF tuners are historical)
│   ├── 99-igvc-rover.rules # udev rules (/dev/ttyMEGA, /dev/rplidar)
│   └── setup_udev_rules.sh
├── tests/                  # pytest unit tests
└── docs/                   # HANDOVER, DECISIONS, UPDATES, SPEC_CONFLICTS, protocol, wiring, BOM
```

### Topics

The frozen contract with publishers and subscribers is [CLAUDE.md](CLAUDE.md) section 3.

| Topic | Type | Purpose |
| :--- | :--- | :--- |
| `/encoder_state` | `igvc_msgs/EncoderState` | Tick deltas (0 on the real rover), seq, E-stop state |
| `/imu/data` | `sensor_msgs/Imu` | BNO085 orientation and rates, 100 Hz |
| `/scan` | `sensor_msgs/LaserScan` | RPLiDAR, 10 Hz |
| `/camera/image_raw` | `sensor_msgs/Image` | Camera frames |
| `/pose`, `/odometry/filtered_own` | `PoseStamped`, `Odometry` | Fused pose, 50 Hz |
| `/vo_speed` | `geometry_msgs/Vector3Stamped` | Ground speed from the flow sensor / sim flow / camera VO |
| `/battery_voltage` | `std_msgs/Float32` | Mega frame `0x03`, for the motor model |
| `/cmd_vel` | `geometry_msgs/Twist` | Planner output |
| `/cmd_vel_plant` | `geometry_msgs/Twist` | Opt-in simulated motor plant (`IGVC_SIM_PLANT_RELAY=1`) |
| `/obstacle_list`, `/dynamic_obstacles` | `igvc_msgs/ObstacleList` | LiDAR clusters, moving obstacles |
| `/target_waypoint`, `/target_heading` | `PoseStamped`, `Vector3` | Goal and final heading |
| `/speed_limit` | `std_msgs/Float32` | Sign speed cap |
| `/lane_offset`, `/lane_offset_v2` | `geometry_msgs/Vector3` | Lane cue (offset, heading error, confidence) |
| `/qr_detection`, `/checkpoint_correction` | `igvc_msgs` | QR checkpoint reset |
| `/slip_ratio` | `igvc_msgs/SlipRatio` | Traction metric |
| `/arm_cmd`, `/arm_feedback` | `igvc_msgs` | Arm targets and measured joints / grip current |
| `/payload_target`, `/planner_pause` | `PointStamped`, `Bool` | Payload position, vision grasp drives `/cmd_vel` |
| `/estop` | `std_msgs/Bool` | Software E-stop latch |

---

## 8. Build and run

### 8.1 Build

```bash
source /opt/ros/jazzy/setup.bash
cd igvc-rover-master          # repository root
colcon build --symlink-install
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

The code default `speed_source` is still `encoders`; the real rover has none. Start it with:

```bash
ros2 launch igvc_bringup rover_bringup.launch.py speed_source:=fused use_camera_speed:=false
```

Use `speed_source:=flow` once the flow sensor and its driver exist. Other arguments: `imu_source` (`serial` / `bno08x_driver` / `i2c`), `use_battery_voltage` (default `false` until the divider is measured).

### 8.4 Simulator

```bash
ros2 launch igvc_simulation simulation.launch.py
```

`IGVC_SIM_FLOW=1` adds the simulated flow sensor; `IGVC_SIM_PLANT_RELAY=1` adds the battery/slip motor plant.

---

## 9. Tests

```bash
python3 tools/validation/validate_workspace.py   # static rules; zero errors before every commit
python3 -m pytest tests                          # unit tests (source the workspace first)
```

Gazebo suites are in [tools/validation/robust](tools/validation/robust/README.md): S0 conformance, S1 navigation, S2 camera, S2b sign actions, S2c decision zone, S3 moving obstacles, S4/S4b arm and vision grasp, S5 parking, S6 E-stop/watchdog, S7 boundary, S8 endurance, S9 full mission, S10 ramp sweep, S11 cone in lane, S12 grasp from driving, plus `loc_drift`, `vo_probe` and `odo_fused`. Run **one suite at a time** (they share Gazebo):

```bash
flock /tmp/gz.lock python3 tools/validation/robust/s1_navigation.py
```

The older `tools/validation/stage_*.py` and `verify_*_suite.py` scripts are from the original report and are not the acceptance tests.

### 9.1 Tuning and dashboard

`python3 tools/tuning/tuner_menu.py` opens the keyboard tuners. The arm jogger and the IK tuner apply; the motor PID tuner and the APF tuner do not (the drive is open loop and APF is retired). `ros2 run igvc_bringup dashboard_node` serves a web console on port 8080; its PID and APF tabs are historical too.

---

## 10. License and maintainers

- **Competition**: GUJCOST Robofest 6.0, IGVC Senior Category
- **Author & Maintainer**: Himay Shah (Nirma University)
- **License**: MIT License
