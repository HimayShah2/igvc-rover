# IGVC Rover — Ground Truth Reference

> **PURPOSE**: This file is a short ground-truth summary for AI agents and humans.
> Read it before you write or change code.
>
> **PRIORITY**: `CLAUDE.md` (and its byte-identical twin `AGENTS.md`) in the repo root is the master ground truth.
> If this file and `CLAUDE.md` disagree, **`CLAUDE.md` wins**. Then fix this file.
> Decision history: `docs/DECISIONS.md`. Byte layout of the serial link: `docs/mega_protocol.md`.
> Unknown fact? Write **ASSUMED** or **not verified**. Do not invent hardware, pins, datasheet values or APIs.
>
> **STATUS (2026-12-06)**: Nothing here was run on the real rover yet. The firmware compiles and its byte protocol is tested on the host against the Python bridge. It is NOT bench-verified on a wired board.

---

## 1. Hardware Manifest (EXACT — Do Not Guess)

| Component | Real part | Qty | Interface | Notes |
|-----------|-----------|-----|-----------|-------|
| Main compute | Raspberry Pi 5 16 GB (aarch64) | 1 | — | Ubuntu 24.04 (Noble), ROS 2 Jazzy. **No CUDA, no NVIDIA GPU.** (The original report said Jetson Orin Nano: we do NOT have one.) |
| Low-level MCU | **One Arduino Mega 2560** (ATmega2560) | 1 | One USB-Serial link, `/dev/ttyMEGA`, 115200 8N1 | Replaced the two ESP32 boards (decision 2026-11-27). 8 KB SRAM, 5 V logic. |
| IMU | BNO085 9-DOF breakout | 1 | I2C on the Mega (SDA 20, SCL 21), address `0x4A` (ALT `0x4B`) | UNVERIFIED: breakout 5 V tolerance on I2C. Onboard fusion gives the quaternion. |
| LiDAR | RPLiDAR C1/M1/R2 | 1 | USB direct to the Pi | 2D scan. udev aliases `/dev/rplidar` and `/dev/ttyRPLIDAR`. Mounted with a 230 deg field of view (`lidar_fov_deg`); the obstacle clusters use 200 deg. |
| Camera | USB webcam FINGERS 722 (720p) is in the 2026-12-01 quotation; field of view NOT published | 1 | USB | RPi Camera Module 3 Wide (CSI) is only a recommendation, not bought. See `docs/camera_recommendations.md`. |
| Drive motors | **Rhino IG32, 12 V planetary geared DC, NO encoder** | 6 | Open loop through 2 PWM pairs | Source: `docs/INVENTORY_FINAL.md`. 60 RPM no-load, 7.5 A max load, stall current not stated. (The RMCS-5030 with a 39,524 CPR encoder in older documents is NOT fitted.) |
| Motor drivers | 2x Rhino MD20Amp, one per side (6 BTS7960 are spare) | 2 | Mega PWM + DIR: left PWM 5 / DIR 2, right PWM 6 / DIR 7 | All motors of a side get the same duty (3 motors in parallel per driver). See `docs/bringup/WIRING_HARNESS.md`. |
| Arm servos | **RKI-1248** (6-8.4 V, 1.52 N·m at 6 V) | 5 | Mega pins 22-26, Servo library | Real arm is **3-DOF (waist, shoulder, elbow) + 1-DOF gripper**, no wrist (`ARM_HAS_WRIST 0`). The code drives it as 3-DOF (`arm_dof` 3, wrist fixed at `arm_wrist_fixed`); the simulator URDF still has a wrist joint. Separate 6-7.4 V buck rail. **The PoC runs without the arm** (`arm_enabled` default `false`). |
| Speed sensor | MicoAir MTF-02P optical flow + ToF | 1 | Mega USART1 (pin 19) through a level shifter, MicoLink | In the 2026-12-01 quotation. Baud, level shifter, axis signs UNVERIFIED. Nothing ran on a real sensor. |
| Battery | 4S LiFePO4 12.8 V, 12 Ah (`docs/BOM_FINAL.md`; older docs say 3S LiPo or 20 Ah) | 1 | Divider (ratio 4.0, placeholder) into Mega A1 | Re-check with real prices. |
| Side ToF sensors | planned on all 4 sides | 0 | — | NOT bought, NOT wired, no topic. A new topic needs the owner's OK. |

### Critical Hardware Facts (Anti-Hallucination)
- **NO CUDA/GPU** on the Pi 5. YOLOv8-nano runs on CPU (ONNX Runtime / PyTorch CPU / NCNN) or on the optional Hailo-8L.
- **NO Jetson. NO ESP32 on the rover any more.** The ESP32 firmware is retired and archived in `archive/esp32/`.
- **NO wheel encoders.** The Mega sends the six tick fields of frame `0x01` as 0. Speed comes from the MTF-02P flow sensor fused with the IMU (`speed_source:=flow`, the default), with a motor model at low weight. `speed_source:=encoders` is NOT supported (the node raises an error).
- **IMU is the only heading source.** Wheels are not used for heading (skid-steer scrub).
- **The Mega is not Linux.** Bare-metal AVR: no dynamic allocation, no large buffers, no ROS client library on it.
- **BNO085 is I2C**, address `0x4A` (default) or `0x4B` (ALT).
- **RPLiDAR is UART-over-USB** (shows as `/dev/ttyUSBx`; the udev rule gives the aliases).
- **The Mega connects as `/dev/ttyMEGA`** (udev alias in `tools/99-igvc-rover.rules`).

## 2. Software Stack (EXACT Versions)

| Software | Version | Why |
|----------|---------|-----|
| OS | Ubuntu 24.04 LTS (Noble Numbat) | Matches the Pi 5 image |
| ROS 2 | **Jazzy Jalisco** | Distro for Ubuntu 24.04 |
| Simulator | Gazebo Harmonic (`ros_gz`) | Pairs with Jazzy |
| Python | 3.12 (system default on Noble), no `distutils` | Ships with Ubuntu 24.04 |
| OpenCV | 4.x (pip or apt) | Perception |
| PlatformIO | latest | Mega firmware build (`firmware/mega_controller`, board `megaatmega2560`, Arduino framework) |

### ROS 2 Jazzy Facts (Anti-Hallucination)
- Package prefix: `ros-jazzy-*` (NOT humble, NOT iron, NOT rolling)
- Source setup: `source /opt/ros/jazzy/setup.bash`
- Build tool: `colcon build --symlink-install`
- Python packages use `ament_python`; interface and C++ packages use `ament_cmake`
- Message generation uses `rosidl_default_generators`
- `setup.py` uses `from setuptools import setup` (never `catkin_pkg`, never `distutils`)
- `package.xml` format version 3
- Launch files are Python (`.launch.py`), never XML
- `rclpy` is Python only; `rclcpp` is C++ only

## 3. ROS 2 Topic Contract

The full frozen table (publishers, subscribers, rates, purpose) is **CLAUDE.md section 3**. Do not rename or add a topic without updating that table first (new topics need the owner's OK). This list is a summary only.

| Topic | Message Type | Publisher | Notes |
|-------|-------------|-----------|-------|
| `/encoder_state` | `igvc_msgs/msg/EncoderState` | `serial_bridge_node` (rover) / `simulated_mega_bridge` (sim) | Only `seq` and `estop` carry data (ticks always 0). `pose_estimator_node` does NOT subscribe; `dashboard_node` does. |
| `/imu/data` | `sensor_msgs/msg/Imu` | `serial_bridge_node` | 100 Hz; the heading source |
| `/scan` | `sensor_msgs/msg/LaserScan` | `rplidar_node` | 10 Hz |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | `camera_driver_node` (`camera_ros`) / Gazebo bridge | 15-30 Hz |
| `/camera/image_annotated/compressed` | `sensor_msgs/msg/CompressedImage` | `image_transport` `republish` (`compress_camera`: default true in `sensors.launch.py`, false in `simulation.launch.py`) | JPEG copy of `camera_node`'s annotated image for the tuning GUI over Wi-Fi |
| `/pose` | `geometry_msgs/msg/PoseStamped` | `pose_estimator_node` | 50 Hz, odom frame |
| `/odometry/filtered_own` | `nav_msgs/msg/Odometry` | `pose_estimator_node` | 50 Hz |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `local_planner_node` | 10-20 Hz, to `serial_bridge_node` |
| `/obstacle_list` | `igvc_msgs/msg/ObstacleList` | `lidar_obstacle_node` | 10 Hz |
| `/dynamic_obstacles` | `igvc_msgs/msg/ObstacleList` | `dynamic_obstacle_node` | 10 Hz |
| `/target_waypoint` | `geometry_msgs/msg/PoseStamped` | `task_state_machine_node` | Event |
| `/target_heading`, `/speed_limit`, `/planner_pause` | `Vector3`, `Float32`, `Bool` | `task_state_machine_node` | Event |
| `/arm_cmd` / `/arm_feedback` | `igvc_msgs/msg/ArmCommand` / `ArmFeedback` | `task_state_machine` / `serial_bridge_node` | Not used while `arm_enabled` is `false` |
| `/payload_target` | `geometry_msgs/msg/PointStamped` | `camera_node` | Arm pick only |
| `/qr_detection` | `igvc_msgs/msg/QRDetection` | `camera_node` | Route choice only (LEFT / RIGHT / STRAIGHT). **QR codes do NOT correct the pose** (removed 2026-12-03). |
| `/checkpoint_correction` | `igvc_msgs/msg/CheckpointCorrection` | `checkpoint_correction_node` | x, y fix from a **LiDAR landmark match**; heading is never touched. The landmark map is the ASSUMED simulator layout. |
| `/slip_ratio` | `igvc_msgs/msg/SlipRatio` | `slip_detector_node` | Motor model vs `/vo_speed` (no encoders) |
| `/vo_speed` | `geometry_msgs/msg/Vector3Stamped` | `sim_flow_sensor_node` (sim) / `serial_bridge_node` with `enable_flow_vo:=true` (rover, default false) / `visual_odometry_node` | Ground speed; `z` = quality |
| `/battery_voltage` | `std_msgs/msg/Float32` | `serial_bridge_node` (Mega frame `0x03`) / `simulated_mega_bridge` | 5 Hz |
| `/lane_offset`, `/lane_offset_v2`, `/lane_tape_points` | `Vector3`, `Vector3`, `PointCloud2` | `lane_estimator_node` / `camera_node` | Camera lane cue = soft guidance; LiDAR keeps the veto |
| `/estop` | `std_msgs/msg/Bool` | safety / test harness | `True` = latched brake |

## 4. Custom Message Definitions (as in `src/igvc_msgs/msg/`)

If a file in `src/igvc_msgs/msg/` differs from this list, the `.msg` file wins.

### EncoderState.msg
```
int32[6] ticks          # Always 0 on the real rover (no wheel encoders). Order: FL, ML, RL, FR, MR, RR
uint32 seq              # Sequence counter from the Mega
bool estop              # Hardware E-stop: true = triggered / motors disarmed
```

### Obstacle.msg
```
float32 x               # meters, base_link or odom frame
float32 y
float32 radius          # approximate radius (m)
```

### ObstacleList.msg
```
std_msgs/Header header
Obstacle[] obstacles
```

### ArmCommand.msg
```
float32[4] joint_angles   # radians [base_yaw, shoulder_pitch, elbow_pitch, wrist_pitch] (the real arm has no wrist)
bool gripper_close        # true = close, false = open
```

### ArmFeedback.msg
```
float32[4] joint_positions  # radians, same order
bool gripper_state          # true = closed
float32 grip_current        # amps
```

### QRDetection.msg
```
std_msgs/Header header
string tag_id              # decoded QR text
float32 x
float32 y
uint8 checkpoint_id
```

### CheckpointCorrection.msg
```
float32 x
float32 y
uint8 checkpoint_id        # 200 = LiDAR landmark fix
```

### SlipRatio.msg
```
float32 ratio              # 0.0 = pure rolling, 1.0 = total slip
bool traction_loss         # true above the threshold
```

## 5. Mega-RPi Serial Protocol

Frame: `[0xAA] [MSG_ID] [LEN] [PAYLOAD (LEN bytes)] [CHECKSUM]`. `CHECKSUM` = XOR of `MSG_ID`, `LEN` and every payload byte. All multi-byte values are little-endian. One USB-Serial port, `/dev/ttyMEGA`, 115200 8N1. Byte-accurate source: `docs/mega_protocol.md` and CLAUDE.md section 5.

| MSG_ID | Direction | Content | LEN | Rate |
|---|---|---|---|---|
| `0x01` | Mega to Pi | EncoderState `<6iIB` (ticks always 0; `seq`, estop) | 29 | 50 Hz |
| `0x02` | Mega to Pi | ArmFeedback v2 `<4fBf` + `<HHHBBBI` | 34 (21 = old firmware) | 20 Hz |
| `0x03` | Mega to Pi | Battery voltage `<f` (V) | 4 | 5 Hz |
| `0x04` | Mega to Pi | MTF-02P flow + ToF sample (`<IhhBBBB`) | 12 | at most 25 Hz |
| `0x10` | Pi to Mega | CmdVel `<2f` (v m/s, omega rad/s) | 8 | 10-20 Hz |
| `0x11` | Pi to Mega | ArmCommand `<4fB` | 17 | Event |
| `0x12` | Pi to Mega | SoftEstop (1 = latch, 0 = clear) | 1 | On change and 2 Hz |
| `0x13` | Pi to Mega | ArmConfig `<4HHBBB` (ramp rates, gripper rate, back-off, stall) | 13 | After each Mega boot and periodically |
| `0x20` | Mega to Pi | IMUData `<10f` (quaternion w,x,y,z; gyro; accel). NOT sent while the BNO085 is silent for more than 100 ms | 40 | 100 Hz |

The Mega applies a 500 ms watchdog on `0x10`: no valid frame in 500 ms sets all motor PWM to 0. The hardware E-stop is a normally-closed switch on pin 30 to GND; an open circuit latches it.

## 6. Mega Pin Assignments (PROPOSED — NOT wired, NOT bench-verified)

Source: `firmware/mega_controller/include/config.h`. Confirm against the real wiring (`docs/bringup/WIRING_HARNESS.md`) before you trust any pin.

```
Left drive   PWM R / L : pin 5 / pin 2   (Timer3, 20 kHz target)
Right drive  PWM R / L : pin 6 / pin 7   (Timer4, 20 kHz target)
Arm servos             : waist 22, shoulder 23, elbow 24, (wrist 25 only if ARM_HAS_WRIST 1), gripper 26
Grip current ADC       : A0
Battery divider ADC    : A1  (ratio 4.0, placeholder)
Hardware E-stop        : pin 30 (normally closed to GND)
BNO085 I2C             : SDA 20, SCL 21 (100 kHz, address 0x4A / 0x4B)
MTF-02P                : Serial1, RX1 = pin 19 (level shifter needed, baud UNVERIFIED)
```
Rules: Mega pins are 5 V logic and drive signal inputs only. The Servo library uses Timer5, so keep motor PWM off pins 44-46. Pins 4 and 13 (Timer0) are kept for `millis`.
Retired ESP32 pin map (GPIO25/26/..., input-only GPIO34-39): see `archive/esp32/`. It does NOT apply.

## 7. Physical Constants

Single source: `src/igvc_description/config/robot_geometry.yaml`. Do not copy these numbers into code; read them with `igvc_description.geometry.geo()`. `tests/test_geometry_consistency.py` fails if files disagree.

```yaml
wheel_radius: 0.09          # m (180 mm wheels; was 0.10, the report said 0.075)
track_width: 0.63           # m, left-to-right wheel centre distance (widest; was 0.653)
wheelbase: 0.80             # m (was 0.754)
footprint: 0.98 x 0.71      # m, planner footprint (was 0.954 x 0.733)
max_wheel_speed: 0.74       # m/s at full duty (firmware V_FULL_DUTY_M_S); 60 RPM x r 0.09 = 0.565 m/s at no load before the motor gain; open-loop duty = speed / 0.74
planner_limits: v <= 0.6 m/s, |omega| <= 1.4 rad/s   # rollout planner, CLAUDE.md section 4.C
```
Measure the real wheels and track on the real rover and change the YAML only. Hardware facts must come from the real part, not from CAD or a report.
Retired: `encoder_cpr 39524` and the RMCS-5030 numbers (no encoder is fitted).

## 8. Competition Task Flow (State Machine)

`task_state_machine_node` runs the mission. The enum `CompetitionState` in that node is the source; read it for changes.

```
INIT → NAVIGATE → (DYNAMIC_STOP, TERRAIN_CROSSING, DECISION_ZONE, PAYLOAD_GRASP) → PARKING → (RETURN_HOME: in the enum, never entered, not implemented) → COMPLETED
  EMERGENCY_STOP (99) can be entered from any state.
```
- NAVIGATE: follow the waypoints; the **rollout planner** (`local_planner_node`) avoids obstacles. APF is retired (2026-11-26).
- Traffic rules: stop sign = stop, hold 3 s, then drive on; RED/AMBER = hold until a confirmed GREEN.
- DECISION_ZONE: a QR code selects the route (LEFT / RIGHT / STRAIGHT) through `igvc_planning/qr_route.py`.
- Crossing movers: wait-and-dash (`igvc_planning/crossing_wait.py`, simulator only; fixed in 7192818, owner reports S9 passes; PoC maps 2 and 5 hold before the mover until timeout). A `movers_enabled` switch is PLANNED, not implemented.
- PAYLOAD_GRASP: one-shot pick and place, off while `arm_enabled` is `false` (the PoC default).

## 9. TF Tree (frames, REP 103 / REP 105)

Axes (REP 103): +X forward, +Y left, +Z up, +yaw counter-clockwise. Frame IDs have no leading slash. `cmd_vel.linear.x > 0` must move the rover forward.

```
odom                       (pose_estimator_node publishes odom -> base_link)
 └── base_link             (at ground level under the chassis centre)
      ├── lidar_link       (static; lidar_x 0.28 m ahead, z 0.30)
      ├── imu_link         (static)
      ├── camera_link      (static; ASSUMED mount, camera_pitch 0.0 rad (level; 0.08 with one camera))
      ├── wheel, rocker, bogie and diff_bar links (URDF, simulator model)
      └── arm_base_link    (static, on the deck)
           └── arm_link_1 .. arm_link_3 (arm_joint_1..3: waist, shoulder, elbow)
                └── gripper_link (arm_joint_4: a wrist joint in the sim URDF, held fixed; the real arm has no wrist)
```
`base_footprint` is the URDF root, joined to `base_link`. No `map -> odom` publisher was found in `pose_estimator_node`: the pose lives in the odom frame (ASSUMED; check before you rely on a `map` frame). Link names come from `src/igvc_description/urdf/rover.urdf.xacro`; the URDF wins over this sketch. Verify any frame claim with a measurement (`ros2 run tf2_ros tf2_echo`, `view_frames`), not by reading code.

## 10. File Naming Conventions

```
ROS 2 packages:     igvc_<subsystem>  (lowercase, underscores)
Python nodes:       <purpose>_node.py
Launch files:       <purpose>.launch.py
Config files:       <purpose>.yaml
Message files:      CamelCase.msg
Mega source:        firmware/mega_controller/src/*.cpp, include/*.h
Documentation:      snake_case.md (existing docs keep their names)
```

---

**LAST UPDATED**: 2026-12-06 (doc audit; synced with CLAUDE.md at master 7d949bb)
**MAINTAINER**: Himay Shah (24BEC129)
