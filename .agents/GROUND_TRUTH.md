# IGVC Rover — Ground Truth Reference

> **PURPOSE**: This file is the SINGLE SOURCE OF TRUTH for the entire project.
> Every AI agent, every coding session, every code review MUST reference this
> file before writing or modifying code. Any deviation from this document is a
> BUG unless explicitly approved and this file is updated first.

---

## 1. Hardware Manifest (EXACT — Do Not Guess)

| Component | Exact Model | Qty | Interface | Notes |
|-----------|-------------|-----|-----------|-------|
| Main Compute | Raspberry Pi 5 16GB | 1 | — | Ubuntu 24.04 (Noble), aarch64 |
| Motor Controller MCU | ESP32-WROOM-32 | 2+ | USB-Serial to RPi | Replaces STM32G474RE from original report |
| IMU | BNO085 breakout | 1 | I2C (via dedicated ESP32) | 9-DOF, onboard quaternion fusion |
| LiDAR | RPLiDAR C1/M1/R2 | 1 | USB direct to RPi | 2D scan, 360° |
| Camera | TBD (to procure) | 1 | USB or CSI | See camera_recommendations.md |
| Drive Motors | RMCS-5030 | 6 | Controlled via ESP32 GPIO/PWM | 12V, 60RPM, 39,524 CPR encoder |
| Motor Drivers | BTS7960 dual H-bridge | 3 | Controlled via ESP32 GPIO | 43A peak/channel |
| Arm Servos | MG996R-class | 5 | Controlled via ESP32 PWM | 4-DOF arm + 1 gripper |
| Battery | 3S LiPo 11.1V | 1 | — | 5000-6000mAh provisional |

### Critical Hardware Facts (Anti-Hallucination)
- **NO CUDA/GPU** on RPi 5. YOLOv8-nano MUST run on CPU or use Hailo-8L accelerator
- **NO Jetson**. The original report references Jetson Orin Nano — we do NOT have one
- **ESP32 replaces STM32**. ESP32-WROOM has different timer/peripheral architecture
- **ESP32 has only 2 hardware timer groups (4 timers total)**. Cannot do 6 independent hardware quadrature channels natively — must use interrupt-based or multiplexed approach
- **BNO085 is I2C**, address 0x4A (default) or 0x4B (ALT)
- **RPLiDAR uses UART-over-USB** (shows as /dev/ttyUSBx)
- **ESP32 connects as /dev/ttyUSBx or /dev/ttyACMx**

## 2. Software Stack (EXACT Versions)

| Software | Version | Why This Version |
|----------|---------|-----------------|
| OS | Ubuntu 24.04 LTS (Noble Numbat) | Running on RPi 5 |
| ROS 2 | **Jazzy Jalisco** | Only LTS distro for Ubuntu 24.04 |
| Python | 3.12 (system default on Noble) | Ships with Ubuntu 24.04 |
| OpenCV | 4.x (via pip or apt) | Perception pipeline |
| PlatformIO | Latest | ESP32 firmware build |
| ESP-IDF | 5.x (via PlatformIO) | ESP32 framework |
| Arduino Core | ESP32 Arduino 3.x | Alternative ESP32 framework |

### ROS 2 Jazzy Facts (Anti-Hallucination)
- Package prefix: `ros-jazzy-*` (NOT humble, NOT iron, NOT rolling)
- Source setup: `source /opt/ros/jazzy/setup.bash`
- Build tool: `colcon build`
- Python packages use `ament_python` build type
- C++ packages use `ament_cmake` build type
- Message generation uses `rosidl_default_generators`
- **setup.py format**: must use `from setuptools import setup` NOT `from catkin_pkg`
- **package.xml format version**: 3 (ament)
- **Launch files**: Python-based (`.launch.py`), NOT XML launch

## 3. ROS 2 Topic Contract (EXACT Names and Types)

These topic names and message types are FROZEN. Do not rename without updating this file.

| Topic | Message Type | Publisher Node | Subscriber Node(s) | Rate |
|-------|-------------|---------------|-------------------|------|
| `/encoder_state` | `igvc_msgs/msg/EncoderState` | `serial_bridge_node` | `pose_estimator_node` | 50 Hz |
| `/imu/data` | `sensor_msgs/msg/Imu` | `serial_bridge_node` (IMU bridge) | `pose_estimator_node`, `slip_detector_node` | 100 Hz |
| `/scan` | `sensor_msgs/msg/LaserScan` | `rplidar_node` (vendor) | `lidar_obstacle_node` | 10 Hz |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | `usb_cam` / `v4l2_camera` (vendor) | `camera_node` | 15-30 Hz |
| `/pose` | `geometry_msgs/msg/PoseStamped` | `pose_estimator_node` | `local_planner_node`, `task_state_machine_node` | 50 Hz |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `local_planner_node` | `serial_bridge_node` | 10-20 Hz |
| `/obstacle_list` | `igvc_msgs/msg/ObstacleList` | `lidar_obstacle_node` | `local_planner_node`, `dynamic_obstacle_node` | 10 Hz |
| `/dynamic_obstacles` | `igvc_msgs/msg/ObstacleList` | `dynamic_obstacle_node` | `task_state_machine_node` | 10 Hz |
| `/target_waypoint` | `geometry_msgs/msg/PoseStamped` | `task_state_machine_node` | `local_planner_node` | Event |
| `/arm_cmd` | `igvc_msgs/msg/ArmCommand` | `task_state_machine_node` | `serial_bridge_node` | Event |
| `/arm_feedback` | `igvc_msgs/msg/ArmFeedback` | `serial_bridge_node` | `task_state_machine_node` | 10 Hz |
| `/qr_detection` | `igvc_msgs/msg/QRDetection` | `camera_node` | `checkpoint_correction_node` | Event |
| `/slip_ratio` | `igvc_msgs/msg/SlipRatio` | `slip_detector_node` | `task_state_machine_node` | 10 Hz |
| `/checkpoint_correction` | `igvc_msgs/msg/CheckpointCorrection` | `checkpoint_correction_node` | `pose_estimator_node` | Event |

## 4. Custom Message Definitions (EXACT — Copy-Paste Safe)

### EncoderState.msg
```
int32[6] ticks          # Tick deltas for 6 motors since last message
uint32 seq              # Sequence number for stale-data detection
bool estop              # E-stop state: true = stopped
```

### Obstacle.msg
```
float32 x               # X position in base_link frame (meters)
float32 y               # Y position in base_link frame (meters)
float32 radius          # Approximate obstacle radius (meters)
```

### ObstacleList.msg
```
std_msgs/Header header
igvc_msgs/Obstacle[] obstacles
```

### ArmCommand.msg
```
float32[4] joint_angles   # Target angles for 4 joints (radians)
bool gripper_close        # true = close gripper, false = open
```

### ArmFeedback.msg
```
float32[4] joint_positions  # Current joint angles (radians)
bool gripper_state          # true = closed
float32 grip_current        # Gripper servo current draw (amps)
```

### QRDetection.msg
```
std_msgs/Header header
string tag_id              # Raw QR/AprilTag content string
float32 x                  # Detected tag position in camera frame (meters)
float32 y                  # Detected tag position in camera frame (meters)
uint8 checkpoint_id        # Mapped checkpoint ID (0-3), 255 = unknown
```

### CheckpointCorrection.msg
```
float32 x                 # Corrected world-frame X position
float32 y                 # Corrected world-frame Y position
uint8 checkpoint_id       # Which checkpoint triggered this correction
```

### SlipRatio.msg
```
float32 ratio             # |v_encoder - v_imu| / (v_encoder + epsilon)
bool traction_loss        # true if ratio exceeds threshold
```

## 5. ESP32-RPi Serial Protocol (EXACT Byte Format)

```
Frame: [0xAA] [MSG_ID] [LEN] [PAYLOAD (LEN bytes)] [CHECKSUM]

START_BYTE:  0xAA (170 decimal)
CHECKSUM:    XOR of all bytes from MSG_ID through last PAYLOAD byte

MSG_ID values:
  0x01 = Encoder State (MCU → RPi), 50 Hz
         Payload: 6×int32 ticks (24 bytes) + uint32 seq (4 bytes) + uint8 estop (1 byte) = 29 bytes
  
  0x02 = Arm Feedback (MCU → RPi), 10 Hz
         Payload: 4×float32 positions (16 bytes) + uint8 gripper (1 byte) + float32 current (4 bytes) = 21 bytes
  
  0x10 = Motion Command (RPi → MCU), 10-20 Hz
         Payload: float32 v (4 bytes) + float32 omega (4 bytes) = 8 bytes
  
  0x11 = Arm Command (RPi → MCU), Event-triggered
         Payload: 4×float32 angles (16 bytes) + uint8 gripper_cmd (1 byte) = 17 bytes

  0x20 = IMU Data (IMU-ESP32 → RPi), 100 Hz
         Payload: 4×float32 quaternion (16 bytes) + 3×float32 gyro (12 bytes) + 3×float32 accel (12 bytes) = 40 bytes

All multi-byte values: LITTLE-ENDIAN (ESP32 native)
```

## 6. ESP32 Pin Assignments (Reference — Adjust to Your Wiring)

### Motor Controller ESP32
```
Motor 1 (Front-Left):   PWM_A=GPIO25, PWM_B=GPIO26, ENC_A=GPIO34, ENC_B=GPIO35
Motor 2 (Mid-Left):     PWM_A=GPIO27, PWM_B=GPIO14, ENC_A=GPIO36, ENC_B=GPIO39
Motor 3 (Rear-Left):    PWM_A=GPIO12, PWM_B=GPIO13, ENC_A=GPIO32, ENC_B=GPIO33
Motor 4 (Front-Right):  PWM_A=GPIO15, PWM_B=GPIO2,  ENC_A=GPIO4,  ENC_B=GPIO16
Motor 5 (Mid-Right):    PWM_A=GPIO17, PWM_B=GPIO5,  ENC_A=GPIO18, ENC_B=GPIO19
Motor 6 (Rear-Right):   PWM_A=GPIO21, PWM_B=GPIO22, ENC_A=GPIO23, ENC_B=GPIO0

NOTE: GPIO34-39 are INPUT-ONLY on ESP32-WROOM. Good for encoders, cannot be used for PWM.
NOTE: GPIO0, GPIO2 have boot-mode implications. Use with caution.
NOTE: 6 motors × 2 encoder pins = 12 interrupt-capable GPIOs needed.
      ESP32 supports interrupts on all GPIOs except input-only pins.
      With 6 motors we may need TWO ESP32s for motor control, or use
      I2C encoder counters (LS7366R) to offload counting.
```

### IMU Bridge ESP32
```
BNO085 SDA:  GPIO21
BNO085 SCL:  GPIO22
BNO085 RST:  GPIO23 (optional)
BNO085 INT:  GPIO19 (optional, for interrupt-driven reads)
I2C Address: 0x4A (SA0=low) or 0x4B (SA0=high)
```

## 7. Physical Constants (EXACT — From RMCS-5030 Datasheet)

```yaml
wheel_radius: 0.05          # meters — MUST MEASURE YOUR ACTUAL WHEELS
wheel_separation: 0.35      # meters — MUST MEASURE center-to-center of left-right wheels
encoder_cpr: 39524          # Counts Per Revolution (output shaft, quadrature)
max_motor_rpm: 60           # At 12V no-load
gear_ratio: 1.0             # Already post-gearbox at output shaft
max_linear_velocity: 0.314  # m/s = 2π × 0.05 × 60/60
max_angular_velocity: 1.80  # rad/s = 2 × max_v / wheel_sep (approximate)
```

## 8. Competition Task Flow (State Machine States)

```
INIT → NAVIGATE → [OBSTACLE_AVOIDANCE] → TERRAIN → DECISION_ZONE → GRASP → PARK → RETURN → DONE

States:
  INIT:               Calibrate IMU, verify sensors, wait for start signal
  NAVIGATE:           Follow waypoint sequence, rollout-planner obstacle avoidance (APF retired 2026-11-26)
  OBSTACLE_AVOIDANCE: Enhanced avoidance when obstacle_list is non-empty
  TERRAIN:            Reduced speed, slip-detection active, careful traversal
  DECISION_ZONE:      Read QR/sign, pick route branch
  GRASP:              Trigger arm IK, approach object, close gripper
  PARK:               Precision approach to final position (tight tolerance)
  RETURN:             Navigate back to checkpoint 0 (world origin)
  DONE:               Stop all actuators, signal completion

  EMERGENCY_STOP:     Can be entered from ANY state via E-stop signal
  DYNAMIC_OBSTACLE:   Substatus within any moving state: STOP → WAIT → RESUME
```

## 9. TF Tree (EXACT Frame Names)

```
map
 └── odom
      └── base_link
           ├── lidar_link        (static, known mount offset)
           ├── imu_link          (static, known mount offset)
           ├── camera_link       (static, known mount offset)
           ├── wheel_fl_link     (rotating)
           ├── wheel_ml_link     (rotating)
           ├── wheel_rl_link     (rotating)
           ├── wheel_fr_link     (rotating)
           ├── wheel_mr_link     (rotating)
           ├── wheel_rr_link     (rotating)
           └── arm_base_link     (static)
                └── arm_joint1   (revolute - waist)
                     └── arm_joint2   (revolute - shoulder)
                          └── arm_joint3   (revolute - elbow)
                               └── arm_joint4   (revolute - wrist)
                                    └── gripper_link
```

## 10. File Naming Conventions

```
ROS 2 packages:     igvc_<subsystem>  (lowercase, underscores)
Python nodes:       <purpose>_node.py
Launch files:       <purpose>.launch.py
Config files:       <purpose>.yaml
Message files:      CamelCase.msg
ESP32 source:       snake_case.cpp / snake_case.h
Documentation:      snake_case.md
```

---

**LAST UPDATED**: 2026-11-19
**MAINTAINER**: Himay Shah (24BEC129)
