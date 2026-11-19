# GUJCOST Robofest 6.0 IGVC Autonomous Rover — Master System Manual
> **Complete Engineering & Operational Guide**
> Designed for Beginners, Systems Engineers, and Pro Developers Alike.
> Covers Hardware, Physical Wiring, Kinematics, Firmware Protocols, Perception, State Machine, Simulation, and Live Field Troubleshooting.

---

## 📑 TABLE OF CONTENTS
1. [Executive Overview: What is this Rover?](#1-executive-overview-what-is-this-rover)
2. [Hardware Reality & Physical Architecture](#2-hardware-reality--physical-architecture)
3. [Electrical Power & Wiring Blueprint](#3-electrical-power--wiring-blueprint)
4. [Mathematical & Kinematic Truth](#4-mathematical--kinematic-truth)
5. [The Autonomous Software Stack (ROS 2 Jazzy)](#5-the-autonomous-software-stack-ros-2-jazzy)
6. [The Vision Subsystem (Worst-Case Robustness)](#6-the-vision-subsystem-worst-case-robustness)
7. [ESP32 Firmware & Binary UART Protocol](#7-esp32-firmware--binary-uart-protocol)
8. [The 4-DOF Manipulator & Arm Control](#8-the-4-dof-manipulator--arm-control)
9. [Step-by-Step Operator Guide: How to Run Everything](#9-step-by-step-operator-guide-how-to-run-everything)
10. [Developer Cheatsheet: How Do I Change X?](#10-developer-cheatsheet-how-do-i-change-x)
11. [Field Troubleshooting Playbook (If X Fails, Do Y)](#11-field-troubleshooting-playbook-if-x-fails-do-y)

---

## 1. EXECUTIVE OVERVIEW: WHAT IS THIS ROVER?

### For the Non-Technical Team Member / Beginner:
Imagine a mini Mars Rover built for outdoor urban courses. It has:
* **6 Big Off-Road Wheels** mounted on a special mechanical balance suspension called a **Rocker-Bogie** (the exact same suspension used on NASA's Curiosity and Perseverance rovers). This allows it to climb over 15°–40° ramps, rocks, curbs, and bumps without getting stuck or flipping over.
* **A Brain (Raspberry Pi 5)**: Runs Ubuntu Linux and ROS 2 (Robot Operating System). It sees the world using a spinning laser (LiDAR) and an HD camera, figures out where it is on the map, avoids obstacles, reads traffic signs, and decides which route to take.
* **Muscle Controllers (ESP32 microcontrollers)**: Two small microcontrollers talk directly to motor drivers to spin the 6 wheels and move a 4-joint robotic arm to pick up objects.
* **Safety First**: If a person walks in front of the rover, it pauses. If a wire disconnects or a computer program freezes, a 500-millisecond hardware watchdog halts the rover immediately. If someone hits the big red Emergency Stop button, all motor power cuts instantly.

### For the Pro Robotics Engineer / Judge:
* **Compute Topology**: Heterogeneous two-tier architecture:
  * **Tier 1 (High-Level Cybernetic Core)**: Raspberry Pi 5 (Quad Cortex-A76 @ 2.4 GHz, 16GB RAM) running ROS 2 Jazzy on Ubuntu 24.04 Noble. Hosts 10–50 Hz nodes for 2D LiDAR clustering, multi-spectral OpenCV perception, analytical inverse kinematics, artificial potential field (APF) local planning, and hierarchical finite-state machine (FSM) arbitration.
  * **Tier 2 (Deterministic Hard Real-Time Core)**: Dual ESP32-WROOM-32 microcontrollers communicating via 115200-baud binary framing with XOR checksums and a 500ms heartbeat failsafe.
* **Kinematics & Localization**: 6WD skid-steer differential kinematics with two-tier state estimation: continuous 50 Hz dead-reckoning utilizing Hillcrest BNO085 9-DOF IMU quaternion attitude as the **sole heading authority** (bypassing instantaneous center of rotation scrub errors), combined with sparse event-triggered absolute Cartesian resets from camera-detected QR checkpoint tags.

```
                    ┌────────────────────────────────────────────────────────┐
                    │               COMPUTE BRAIN (Raspberry Pi 5)           │
                    │   ROS 2 Jazzy | Linux Ubuntu 24.04 LTS (aarch64)      │
                    └────────────┬─────────────────────────────┬─────────────┘
                                 │ USB-Serial                  │ USB-Serial
                                 ▼                             ▼
                    ┌────────────────────────┐    ┌────────────────────────┐
                    │  ESP32 #1: MOTOR & ARM │    │   ESP32 #2: IMU BRIDGE │
                    │  6x Encoders, BTS7960, │    │   BNO085 9-DOF (I2C)   │
                    │  5x Servos, E-Stop     │    │   100 Hz Fused Quats   │
                    └────────────┬───────────┘    └────────────────────────┘
                                 │
           ┌─────────────────────┼─────────────────────┐
           ▼                     ▼                     ▼
     3x Dual BTS7960       6x RMCS-5030          5x MG996R Servos
     43A Motor Drivers     Planetary DC Motors   4-DOF Arm + Gripper
```

---

## 2. HARDWARE REALITY & PHYSICAL ARCHITECTURE

> [!IMPORTANT]
> **Cardinal Anti-Hallucination Guardrail**:
> Physical compute is **Raspberry Pi 5 (NO NVIDIA GPU / NO CUDA)**. Never attempt to compile TensorRT or CUDA code. All vision inference runs via optimized OpenCV and CPU PyTorch/ONNX.

### 2.1 Complete Component Manifest

| Subsystem | Hardware Component | Electrical Specification | Interface / Protocol | Purpose |
| :--- | :--- | :--- | :--- | :--- |
| **Compute Core** | Raspberry Pi 5 (16GB RAM) | 5.1V @ 5.0A USB-PD | Ethernet, USB 3.0, CSI-2 | Runs full ROS 2 stack and vision |
| **Microcontroller 1** | ESP32-WROOM-32 | 3.3V / 5V USB | Hardware UART @ 115200 | 6-wheel PWM, encoder ISRs, servo PWM, E-stop |
| **Microcontroller 2** | ESP32-WROOM-32 | 3.3V / 5V USB | Hardware UART @ 115200 | Dedicated I2C master for BNO085 IMU @ 100 Hz |
| **IMU** | CEVA / Hillcrest BNO085 | 3.3V (I2C: 0x4A) | Fast-mode I2C (400 kHz) | Fused game-rotation vector (heading, pitch, roll) |
| **2D LiDAR** | Slamtec RPLiDAR C1/M1/R2 | 5V @ 1.5A | USB-Serial (/dev/rplidar) | 360° laser scans for obstacles & underpass walls |
| **Main Camera** | RPi Camera Module 3 Wide | CSI-2 / V4L2 | CSI ribbon / USB webcam | 102° FoV RGB for signs, QR tags, and payload |
| **Drive Motors (6x)**| Rhino RMCS-5030 Geared DC| 12V DC, 60 RPM, 40 kgf·cm | Direct shaft couple | 6WD Rocker-Bogie traction on 15°–40° ramps |
| **Encoders (6x)** | Optical Quadrature Encoders | 5V Logic (A/B phases) | 39,524 counts/rev | Wheel displacement measurement |
| **Motor Drivers (3x)**| Dual BTS7960 H-Bridges | 12V Traction, 43A peak | 20 kHz LEDC PWM + Direction| Left/Right 6-channel motor power delivery |
| **Arm Servos (5x)** | TowerPro MG996R Metal Gear | 6V DC Rail (High Current) | 50 Hz PWM from ESP32 | 4-DOF manipulator + 3-finger gripper |

---

## 3. ELECTRICAL POWER & WIRING BLUEPRINT

```
                  ┌────────────────────────────────────────┐
                  │      4S LiFePO4 Battery Pack           │
                  │  12.8V Nominal | 20Ah | 256Wh Capacity │
                  └───────────────────┬────────────────────┘
                                      │ Main 40A Fuse & E-Stop
                                      ▼
             ┌─────────────────────────────────────────────────┐
             │       HEAVY TRACTION BUS (12.8V DC, 12 AWG)      │
             └────────┬───────────────────────┬────────────────┘
                      │                       │
             ┌────────▼────────┐    ┌─────────▼────────┐
             │  3x Dual BTS7960 │    │ 12V -> 5.1V Step- │
             │  Motor Drivers   │    │ Down Buck (10A)   │
             │  (6x Motors)     │    └────────┬─────────┘
             └─────────────────┘              │
                                   ┌──────────▼──────────┐
                                   │ LOGIC BUS (5.1V DC) │
                                   └────┬──────────┬─────┘
                                        │          │
                 ┌──────────────────────▼──┐    ┌──▼───────────────────┐
                 │ Raspberry Pi 5 Compute  │    │ 12V -> 6.0V Step-Down │
                 │ + RPLiDAR C1 + ESP32s   │    │ Buck (5A) for Servos │
                 └─────────────────────────┘    └──────────────────────┘
```

### 3.1 Wiring & Pinout Tables

#### ESP32 Motor Controller Pinout:
> [!WARNING]
> On ESP32, **GPIO 34, 35, 36, and 39 are strictly INPUT-ONLY**. Never assign PWM or output signals to these pins.

| Pin Number | Signal Name | Connected Hardware | Function |
| :--- | :--- | :--- | :--- |
| **GPIO 18** | `PWM_LEFT` | BTS7960 Left H-Bridges (RPWM) | 20 kHz LEDC Motor PWM |
| **GPIO 19** | `DIR_LEFT` | BTS7960 Left H-Bridges (LPWM) | Direction Control |
| **GPIO 22** | `PWM_RIGHT` | BTS7960 Right H-Bridges (RPWM) | 20 kHz LEDC Motor PWM |
| **GPIO 23** | `DIR_RIGHT` | BTS7960 Right H-Bridges (LPWM) | Direction Control |
| **GPIO 25** | `SERVO_BASE` | Arm Joint 1 (Base Yaw) | 50 Hz Servo Signal |
| **GPIO 26** | `SERVO_SHOULDER`| Arm Joint 2 (Shoulder Pitch) | 50 Hz Servo Signal |
| **GPIO 27** | `SERVO_ELBOW` | Arm Joint 3 (Elbow Pitch) | 50 Hz Servo Signal |
| **GPIO 14** | `SERVO_WRIST` | Arm Joint 4 (Wrist Pitch) | 50 Hz Servo Signal |
| **GPIO 12** | `SERVO_GRIP` | Gripper Actuator | 50 Hz Servo Signal |
| **GPIO 34** | `PIN_ESTOP` | Normally-Closed Hardware E-Stop | Active-Low Input Interrupt |
| **GPIO 35** | `ENC_L_A` | Left Encoder Channel A | Interrupt Counter |
| **GPIO 36** | `ENC_L_B` | Left Encoder Channel B | Interrupt Counter |
| **GPIO 39** | `ENC_R_A` | Right Encoder Channel A | Interrupt Counter |
| **GPIO 32** | `ENC_R_B` | Right Encoder Channel B | Interrupt Counter |

#### ESP32 IMU Bridge Pinout:
* **GPIO 21 (SDA)**: BNO085 I2C SDA (Pull-up resistor: 2.2kΩ to 3.3V).
* **GPIO 22 (SCL)**: BNO085 I2C SCL (Pull-up resistor: 2.2kΩ to 3.3V).
* **3V3 & GND**: Clean low-noise regulated rail.

---

## 4. MATHEMATICAL & KINEMATIC TRUTH

### 4.1 Skid-Steer Differential Kinematics
For a rover with track width $W = 0.58\text{ m}$ and wheel radius $r = 0.08\text{ m}$, commanded linear velocity $v$ and angular velocity $\omega$ map to left and right wheel speeds:
$$v_L = v - \frac{\omega W}{2}, \quad v_R = v + \frac{\omega W}{2}$$
$$\omega_{L} = \frac{v_L}{r}, \quad \omega_{R} = \frac{v_R}{r}$$

### 4.2 The Proprietary Two-Tier Pose Estimation Law
Outdoor skid-steer wheels slip laterally during every turn. Traditional wheel odometry integration produces unbounded orientation drift within seconds.
1. **Tier 1: Continuous Dead-Reckoning (50 Hz)**:
   * **Heading $\theta$**: Sourced **strictly** from BNO085 fused IMU yaw: $\theta = \theta_{\text{IMU}}$.
   * **Distance**: Computed from averaged wheel encoder displacement: $\Delta s = \frac{v_L + v_R}{2} \cdot \Delta t$.
   * **State Propagation**:
     $$x_{k+1} = x_k + \Delta s \cdot \cos(\theta)$$
     $$y_{k+1} = y_k + \Delta s \cdot \sin(\theta)$$
2. **Tier 2: Event-Triggered Checkpoint Reset**:
   When the onboard camera scans Checkpoint $i$ QR tag with known arena coordinates $(x_{tag}, y_{tag})$:
   $$x \leftarrow x_{tag}, \quad y \leftarrow y_{tag}$$
   *Heading $\theta$ is NOT reset*, preserving the high-stability attitude reference of the BNO085 sensor hub.

### 4.3 Artificial Potential Field (APF) Motion Planning
Total artificial force vector $\vec{F}_{\text{total}} = \vec{F}_{\text{att}} + \vec{F}_{\text{rep}}$:
* **Attractive Force**: Pulls rover toward current waypoint $\vec{p}_{\text{goal}}$:
  $$\vec{F}_{\text{att}} = k_{\text{att}} \cdot (\vec{p}_{\text{goal}} - \vec{p}_{\text{rover}})$$
* **Repulsive Force**: Pushes rover away from all obstacles within influence distance $d_0 = 1.8\text{ m}$:
  $$\vec{F}_{\text{rep}, j} = \begin{cases} k_{\text{rep}} \left( \frac{1}{d_j} - \frac{1}{d_0} \right) \frac{1}{d_j^2} \hat{u}_{\text{rover} \to \text{obs}, j} & \text{if } d_j \le d_0 \\ 0 & \text{otherwise} \end{cases}$$
* **Local Minima Escape Injection**: If $\|\vec{F}_{\text{total}}\| < 0.08\text{ N}$ while $\|\vec{p}_{\text{goal}} - \vec{p}_{\text{rover}}\| > 0.35\text{ m}$, the planner injects a deterministic orthogonal perturbation angle $\delta\theta \in [\pm 30^\circ, \pm 60^\circ]$ for exactly 1.5 seconds to escape traps between symmetric obstacles.

---

## 5. THE AUTONOMOUS SOFTWARE STACK (ROS 2 JAZZY)

### 5.1 Package Architecture
All packages live in `src/` and are built using ROS 2 Jazzy:
1. **`igvc_msgs`**: Custom message & service definitions (`ObstacleList.msg`, `EncoderState.msg`, `SlipRatio.msg`, `QRDetection.msg`, `ArmCommand.msg`, `ArmFeedback.msg`, `SolveIK.srv`).
2. **`igvc_bringup`**: Master system launch scripts (`rover_bringup.launch.py`, `sensors.launch.py`, `teleop.launch.py`) and parameter YAMLs.
3. **`igvc_description`**: Full URDF / Xacro robot model with rocker-bogie kinematic links and Gazebo Harmonic controller plugins.
4. **`igvc_localization`**: Pose estimator node (50 Hz), BNO085 I2C driver, checkpoint QR corrector, and wheel-slip ratio calculator.
5. **`igvc_perception`**: Camera perception node, 2D LiDAR obstacle clusterer, and dynamic obstacle velocity tracker.
6. **`igvc_planning`**: APF local motion planner and competition hierarchical task state machine.
7. **`igvc_control`**: USB binary serial bridge node and analytical 4-DOF arm inverse kinematics solver.
8. **`igvc_simulation`**: Gazebo Harmonic competition world and bridge configuration.

### 5.2 Frozen Topic & Message Data Contract

| Topic Name | Message Type | Rate | Purpose |
| :--- | :--- | :--- | :--- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 20 Hz | Target forward linear ($v$) and angular ($\omega$) velocity |
| `/pose` | `geometry_msgs/msg/PoseStamped` | 50 Hz | Continuous fused rover pose in world/odom frame |
| `/scan` | `sensor_msgs/msg/LaserScan` | 10 Hz | 2D 360° laser range scan |
| `/imu/data` | `sensor_msgs/msg/Imu` | 100 Hz | Calibrated BNO085 orientation quaternion and angular velocity |
| `/encoder_state` | `igvc_msgs/msg/EncoderState` | 50 Hz | 6x motor tick deltas, packet sequence, and E-stop status |
| `/qr_detection` | `igvc_msgs/msg/QRDetection` | Event | Decoded tag string, normalized coordinates, and checkpoint ID |
| `/checkpoint_correction`| `igvc_msgs/msg/CheckpointCorrection`| Event | Absolute ground-truth position reset $(x, y)$ |
| `/target_waypoint` | `geometry_msgs/msg/PoseStamped` | Event | Active navigation goal dispatched from state machine |
| `/obstacle_list` | `igvc_msgs/msg/ObstacleList` | 10 Hz | Clustered obstacle centroids $(x, y)$ with radii |
| `/dynamic_obstacles`| `igvc_msgs/msg/ObstacleList` | 10 Hz | Tracked moving obstacles with non-zero velocities |
| `/slip_ratio` | `igvc_msgs/msg/SlipRatio` | 10 Hz | Wheel-slip metric $s = \frac{\|v_{enc} - v_{imu}\|}{v_{enc} + \epsilon}$ |
| `/arm_cmd` | `igvc_msgs/msg/ArmCommand` | Event | 4x joint angles (rad) + gripper state (0=open, 1=close) |
| `/arm_feedback` | `igvc_msgs/msg/ArmFeedback` | 10 Hz | Measured joint angles and grip current stall reading |

---

## 6. THE VISION SUBSYSTEM (WORST-CASE ROBUSTNESS)

Located at [src/igvc_perception/igvc_perception/camera_node.py](file:///home/mouse/igvc_rover_ws/src/igvc_perception/igvc_perception/camera_node.py).

```
   Raw Camera Frame (/camera/image_raw)
                 │
                 ▼
   ┌─────────────────────────────────────────────────────────┐
   │  Illumination-Adaptive Normalization & Sharpness Engine │
   │  - LAB color space luminance analysis                   │
   │  - Tunnel (<65 L): Adaptive Gamma + CLAHE equalizing    │
   │  - Sun Glare (>195 L): Highlight suppression mapping   │
   │  - Blur (<50 Lap): Unsharp masking edge restoration     │
   └─────────────────────────────┬───────────────────────────┘
                                 │
           ┌─────────────────────┴─────────────────────┐
           ▼                                           ▼
┌───────────────────────────────┐     ┌──────────────────────────────────┐
│ Multi-Stage QR / Tag Engine   │     │ Multi-Aspect Feature & Sign Core │
│ 1. Raw pyzbar                 │     │ 1. Red STOP Sign                 │
│ 2. OpenCV QRCodeDetector      │     │ 2. Directional Arrows (L / R)    │
│ 3. LAB CLAHE Equalization     │     │ 3. Traffic Lights (Red/Amb/Grn)  │
│ 4. Dynamic Otsu Thresholding  │     │ 4. Speed Limit Signs             │
│ 5. Scale Pyramid (1.5x center)│     │ 5. Parking Bay / 'P' Signs       │
│ 6. Homography Quad Unwarp     │     │ 6. Zebra Pedestrian Crossings    │
│ (Tie-Break: Largest BBox)     │     │ 7. Payload Target Object         │
└──────────────┬────────────────┘     │ 8. Traffic Cones                 │
               │                      └────────────────┬─────────────────┘
               │                                       │
               │      ┌────────────────────────────────▼─────────────────┐
               │      │ Rolling Temporal Consensus Buffer (N=5 window)   │
               │      │ - STOP / Red Signal: 2 confirmations             │
               │      │ - Turn Arrows: 3 confirmations                   │
               │      │ - None-padded to flush isolated glitches         │
               │      └────────────────────────┬─────────────────────────┘
               │                               │
               ▼                               ▼
       Emitted Perception Event -> /qr_detection
       Debug Telemetry Stream   -> /camera/image_annotated
```

### 6.1 Recognizing Features Under Edge Cases
1. **Red STOP Signs vs Speed Limit Signs**: Both possess circular red perimeters. `camera_node.py` inspects the central core disc:
   * **Speed Limit**: Core disc has white color ($S_{core} < 70, V_{core} > 140$).
   * **STOP Sign**: Core disc has solid red color ($S_{core} \ge 80$).
2. **Partial Occlusions (Boundary Posts / Foliage)**: A vertical post splitting a sign is re-fused using a horizontal morphological bridging kernel (`cv2.MORPH_RECT, (29, 7)`).
3. **Severe Perspective Distortion**: Oblique viewing angles (up to 60°) on ramps are rectified by detecting the 4-corner bounding quadrilateral and applying `cv2.warpPerspective` to generate a canonical flat $200 \times 200$ square.

---

## 7. ESP32 FIRMWARE & BINARY UART PROTOCOL

Located at [src/igvc_control/igvc_control/serial_bridge_node.py](file:///home/mouse/igvc_rover_ws/src/igvc_control/igvc_control/serial_bridge_node.py) and [firmware/esp32_motor_controller/](file:///home/mouse/igvc_rover_ws/firmware/esp32_motor_controller/).

### 7.1 Byte-Accurate Packet Layout
All UART packets adhere to this structure:
```
[START_BYTE = 0xAA] [MSG_ID (1B)] [LEN (1B)] [PAYLOAD (LEN Bytes)] [XOR_CHECKSUM (1B)]
```
* **Checksum Formula**: `CHECKSUM = MSG_ID ^ LEN ^ PAYLOAD[0] ^ ... ^ PAYLOAD[LEN-1]`

| Message ID | Direction | Length | Payload Definition | Description |
| :--- | :--- | :---: | :--- | :--- |
| **`0x01`** | ESP32 $\to$ RPi | 18 Bytes | `int16_t ticks[6]` (12B), `uint32_t seq` (4B), `uint8_t estop` (1B), `uint8_t pad` (1B) | Encoder tick deltas & E-stop status @ 50 Hz |
| **`0x02`** | ESP32 $\to$ RPi | 10 Bytes | `int16_t joints[4]` (8B, in mrad), `uint8_t grip_state` (1B), `uint8_t grip_cur` (1B) | Arm feedback & stall current @ 10 Hz |
| **`0x10`** | RPi $\to$ ESP32 | 4 Bytes | `int16_t v_linear_mm_s` (2B), `int16_t omega_mrad_s` (2B) | Commanded drive velocity @ 20 Hz |
| **`0x11`** | RPi $\to$ ESP32 | 9 Bytes | `int16_t target_joints[4]` (8B, in mrad), `uint8_t target_grip` (1B) | Arm posture command |
| **`0x20`** | ESP32 $\to$ RPi | 16 Bytes | `int16_t q_w, q_x, q_y, q_z` (8B), `int16_t gyro_x, gyro_y, gyro_z` (6B), `uint16_t seq` (2B) | IMU orientation stream @ 100 Hz |

### 7.2 Safety Watchdog & Failsafe Rule
The ESP32 firmware executes a hard hardware watchdog:
* If no valid `0x10` packet is received within **500 ms**, the microcontroller automatically overrides all 6 motor PWM outputs to zero (neutral brake).
* If the hardware Emergency Stop button is depressed, pin `GPIO34` goes LOW, immediately killing PWM signals and setting the `estop` flag in `0x01`.

---

## 8. THE 4-DOF MANIPULATOR & ARM CONTROL

Located at [src/igvc_control/igvc_control/arm_manipulator_node.py](file:///home/mouse/igvc_rover_ws/src/igvc_control/igvc_control/arm_manipulator_node.py) and [src/igvc_control/igvc_control/arm_ik_solver_node.py](file:///home/mouse/igvc_rover_ws/src/igvc_control/igvc_control/arm_ik_solver_node.py).

### 8.1 Arm Geometry & Closed-Form Analytical IK
Link lengths:
* $L_1 = 0.12\text{ m}$ (Base to shoulder)
* $L_2 = 0.15\text{ m}$ (Upper arm)
* $L_3 = 0.14\text{ m}$ (Forearm)
* $L_4 = 0.08\text{ m}$ (Wrist to gripper center)

Given target coordinate $(x, y, z)$ in the arm base frame:
1. **Base Yaw $q_1$**:
   $$q_1 = \text{atan2}(y, x)$$
2. **Wrist Center Coordinates**:
   With end-effector pitch angle $\phi = -30^\circ$:
   $$r = \sqrt{x^2 + y^2} - L_4 \cos(\phi), \quad z_w = z - L_1 - L_4 \sin(\phi)$$
3. **Elbow Pitch $q_3$**:
   $$D = \frac{r^2 + z_w^2 - L_2^2 - L_3^2}{2 L_2 L_3}, \quad q_3 = \text{atan2}(-\sqrt{1 - D^2}, D)$$
4. **Shoulder Pitch $q_2$**:
   $$q_2 = \text{atan2}(z_w, r) - \text{atan2}(L_3 \sin(q_3), L_2 + L_3 \cos(q_3))$$
5. **Wrist Pitch $q_4$**:
   $$q_4 = \phi - q_2 - q_3$$

### 8.2 Automated Pick-and-Place State Sequencing
When triggered via `/arm/execute_pickup`:
1. `APPROACH`: Arm unfolds to pre-grasp pose $(x=0.25, y=0.00, z=0.15)$, gripper opens.
2. `REACH`: Arm descends to payload grasping height $(z=0.04)$.
3. `GRIP`: Gripper closes until ADC sense current $> 1.8\text{ A}$ (form closure confirmed).
4. `LIFT`: End-effector ascends vertically to $(z=0.22)$ to clear ground obstacles.
5. `STOW`: Arm retracts to compact travel posture $(q_1=0, q_2=75^\circ, q_3=-110^\circ, q_4=35^\circ)$.

---

## 9. STEP-BY-STEP OPERATOR GUIDE: HOW TO RUN EVERYTHING

### 9.1 Sourcing and Building the Workspace
Always source ROS 2 Jazzy first:
```bash
cd /home/mouse/igvc_rover_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### 9.2 Running Static Workspace Validation
Verify complete workspace integrity with zero errors before launching:
```bash
python3 tools/validation/validate_workspace.py
```

### 9.3 Running the Complete Validation Test Battery
All verification suites run standalone and print structured results:
```bash
# 1. Step-by-Step Movement & Perception Stages
python3 tools/validation/stage_01_basic_movement.py
python3 tools/validation/stage_02_advance_movement.py
python3 tools/validation/stage_03_localisation.py
python3 tools/validation/stage_04_vision.py

# 2. Extreme Vision Stress Suite (Tunnel, Glare, Occlusions, 100 Clutter Scenes)
python3 tools/validation/verify_vision_stress_suite.py

# 3. Physics, Torque, Battery Load, & Electrical Audit
python3 tools/validation/verify_physics_electrical.py

# 4. Proof of Concept (PoC) Competition Suite (100 Marks)
python3 tools/validation/verify_poc_round_suite.py

# 5. Grand Finale & Bonus Competition Suite (110 Marks)
python3 tools/validation/verify_grand_finale_suite.py
```

### 9.4 Launching on Physical Hardware
1. **Check USB Devices**:
   ```bash
   ls -l /dev/ttyUSB*
   # Should show ESP32 motor controller, ESP32 IMU bridge, and RPLiDAR
   ```
2. **Launch Sensors Only**:
   ```bash
   ros2 launch igvc_bringup sensors.launch.py
   ```
3. **Launch Complete Autonomous Stack**:
   ```bash
   ros2 launch igvc_bringup rover_bringup.launch.py
   ```
4. **Manual Joystick / Teleoperation Test**:
   ```bash
   ros2 launch igvc_bringup teleop.launch.py
   ```

### 9.5 Launching in Gazebo Simulation
```bash
ros2 launch igvc_simulation simulation.launch.py
```
To view live topics:
```bash
# Monitor rover pose
ros2 topic echo /pose

# Monitor camera detections
ros2 topic echo /qr_detection

# View raw LiDAR stream rate
ros2 topic hz /scan
```

---

## 10. DEVELOPER CHEATSHEET: HOW DO I CHANGE X?

### 1. How do I add or modify Checkpoint QR coordinates?
* **File to Edit**: [src/igvc_bringup/config/checkpoint_map.yaml](file:///home/mouse/igvc_rover_ws/src/igvc_bringup/config/checkpoint_map.yaml)
* **What to change**: Update `x` and `y` coordinates (in meters) under each checkpoint key:
  ```yaml
  checkpoints:
    IGVC_CP_01:
      x: 5.0
      y: 0.0
      description: "Checkpoint 1 - Post Ramp"
  ```

### 2. How do I change the maximum speed or acceleration?
* **File to Edit**: [src/igvc_planning/igvc_planning/local_planner_node.py](file:///home/mouse/igvc_rover_ws/src/igvc_planning/igvc_planning/local_planner_node.py)
* **Parameters to change**:
  * `max_linear_speed`: Default is `0.8` m/s.
  * `max_linear_accel`: Default is `1.2` $\text{m/s}^2$ (slew-rate ramp limit).
  * `max_angular_speed`: Default is `1.0` rad/s.

### 3. How do I adjust APF obstacle avoidance margins?
* **File to Edit**: [src/igvc_planning/igvc_planning/local_planner_node.py](file:///home/mouse/igvc_rover_ws/src/igvc_planning/igvc_planning/local_planner_node.py)
* **Parameters to change**:
  * `d_obs_influence`: Default `1.8` m (distance where repulsive force begins).
  * `k_rep`: Default `0.6` (repulsive gain). Increase if the rover gets too close to cones.
  * `k_att`: Default `1.0` (attractive gain toward goal).

### 4. How do I change camera exposure or add a new sign class?
* **File to Edit**: [src/igvc_perception/igvc_perception/camera_node.py](file:///home/mouse/igvc_rover_ws/src/igvc_perception/igvc_perception/camera_node.py)
* **Method to edit**: Modify `detect_traffic_features_and_signs()` to adjust color HSV thresholds or add custom contour filters.

### 5. How do I modify the pick-and-place arm height?
* **File to Edit**: [src/igvc_control/igvc_control/arm_manipulator_node.py](file:///home/mouse/igvc_rover_ws/src/igvc_control/igvc_control/arm_manipulator_node.py)
* **What to change**: Update target coordinate arrays in `execute_pickup()` (e.g. change reach height $z$ from `0.04` to `0.06` if picking up an object from a raised pedestal).

---

## 11. FIELD TROUBLESHOOTING PLAYBOOK (IF X FAILS, DO Y)

| Symptom / Error | Root Cause | Exact Solution |
| :--- | :--- | :--- |
| **Rover drives in circles or turns opposite to command** | Motor polarities swapped or left/right channel inverted | Swap RPWM and LPWM wiring on the corresponding BTS7960 driver, or invert the sign of $v_L$ in [src/igvc_control/igvc_control/serial_bridge_node.py](file:///home/mouse/igvc_rover_ws/src/igvc_control/igvc_control/serial_bridge_node.py). |
| **Motors jerk and freeze after 500 ms** | ESP32 watchdog triggered due to missing `/cmd_vel` | Check that `serial_bridge_node` is publishing at $\ge 10\text{ Hz}$. Check USB cable connection to `/dev/ttyUSB_MOTOR`. |
| **Camera node doesn't detect QR code** | Direct sunlight glare, tunnel darkness, or tilted tag | Confirm [camera_node.py](file:///home/mouse/igvc_rover_ws/src/igvc_perception/igvc_perception/camera_node.py) is running; multi-stage CLAHE and quadrilateral homography unwarper will automatically adjust. If still failing, verify image brightness on `/camera/image_annotated`. |
| **LiDAR topic `/scan` is empty or 0 Hz** | USB permissions issue or incorrect baud rate | Run `sudo chmod 666 /dev/rplidar` or verify `serial_baudrate` is set to `460800` (for C1/M1) or `115200` (for A-series) in `sensors.launch.py`. |
| **Heading drifts rapidly on turns** | IMU heading authority was bypassed or IMU uncalibrated | Verify `/imu/data` is active. Ensure `pose_estimator_node.py` is receiving quaternion yaw from BNO085. Never integrate wheel velocities for heading. |
| **Rover gets stuck between two symmetric cones** | Artificial Potential Field local minimum trap | The local minima escape routine will automatically fire after $0.15\text{ s}$ of zero force, injecting a $\pm 45^\circ$ escape vector. |
| **Arm gripper slips off object** | Insufficient grip clamping force or misalignment | Ensure 6V servo rail has full 5A capacity. Check that the gripper rubber pads are clean and increase grip servo closure angle in `arm_manipulator_node.py`. |
| **`colcon build` fails with `distutils` error** | Python 3.12 compatibility issue | Python 3.12 removed `distutils`. Ensure package `setup.py` uses `from setuptools import setup`. |
