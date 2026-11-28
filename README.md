# GUJCOST Robofest 6.0: IGVC Autonomous Rover Engineering Architecture

> **Picking this up? Start with [docs/HANDOVER.md](docs/HANDOVER.md)**: current status of every stage, how to run the tests, known problems and next steps.
>
> **Status (2026-11-28, headless Gazebo only, not run on the real rover):** S1 navigation 12/12, S2 camera 23/23, S4b vision grasp 4/4, S5 parking 6/6, S12 grasp from driving 6/6. S3 moving obstacles 8/10, S10 ramp sweep 5/10, S11 cone in lane 1/3. S9 full mission 2/2 (510 s and 517 s of 539 s). S2b sign actions 9/9 on the latest run (an earlier run on the same commit had the stop sign 0.3 m too early, cause unknown). S8 endurance has no result yet.

## 1. Executive Summary & Hardware Realities

This repository contains the complete autonomous robotics stack, embedded firmwares, simulation environments, and validation test suites for the GUJCOST Robofest 6.0 Intelligent Ground Vehicle Competition (IGVC). The platform is an autonomous 6-wheel-drive (6WD) rocker-bogie mobile robot designed for GPS-denied environments, high-friction terrain, steep grade crossings, visual lane following, obstacle negotiation, and multi-stage payload manipulation.

### Hardware Realities Manifest

| Subsystem | Physical Hardware Component | Operating Specifications | Architectural Rationale & Constraints |
| :--- | :--- | :--- | :--- |
| Primary Compute | Raspberry Pi 5 (16 GB LPDDR4X) | 4-core ARM Cortex-A76 @ 2.4 GHz, aarch64 | Zero GPU acceleration. All computer vision and neural inference run on CPU or optional Hailo-8L NPU. TensorRT and CUDA pipelines are strictly banned. |
| Host Operating System | Ubuntu 24.04.5 LTS (Noble Numbat) | Linux kernel 6.8 (aarch64) | Python 3.12 default (distutils completely removed; PEP 668 managed). Requires setuptools and ament build tools. |
| Middleware & Framework | ROS 2 Jazzy Jalisco | ROS 2 Jazzy binaries and custom ament packages | Pure ROS 2 Python (ament_python) and C++ (ament_cmake) nodes. Zero ROS 1 legacy contamination. |
| Motor Controller MCU | ESP32-WROOM-32D | Dual Xtensa LX6 @ 240 MHz, 520 KB SRAM | Dedicated to 6-channel 20 kHz LEDC motor PWM, high-rate ISR quadrature counting, active-low E-stop, and 500 ms motion watchdog. Connected via USB. |
| Manipulator MCU | ESP32-WROOM-32D | Dual Xtensa LX6 @ 240 MHz, 520 KB SRAM | Dedicated to 5-channel 50 Hz servo PWM generation (4-DOF arm + gripper) and 12-bit ADC grip current monitoring. Connected via USB. |
| Attitude & Heading Sensor | Hillcrest Laboratories BNO085 | 9-DOF IMU with integrated ARM Cortex-M0+ Sensor Hub | Hardware I2C bus (/dev/i2c-1). Outputs fused attitude quaternions at 100 Hz. Sole heading authority for the rover. |
| Planar Laser Rangefinder | Slamtec RPLiDAR (C1 / M1 / R2) | 2D 360-degree laser rangefinder, 12 m range, 10 Hz scan rate | Connected via USB (/dev/rplidar udev symlink). Primary sensor for potential field obstacle avoidance and occupancy grid mapping. |
| Visual Perception | RPi Camera Module 3 Wide | 12 MP Sony IMX708, 102-degree diagonal FoV, CSI-2 ribbon | CSI-2 interface directly into RPi 5 ISP, preventing USB bus saturation. QR code ground-truth localization and sign recognition. |
| Traction Motors (6x) | Rhino RMCS-5030 / RMCS-5034 | 12V DC Planetary Geared, 60 RPM no-load, 40 kgf-cm rated | Rear output shaft optical quadrature encoder delivering 39,524 counts per revolution (CPR) on the wheel output. |
| Motor Drivers (3x) | BTS7960 Dual H-Bridge Modules | Dual Infineon BTN7960 high-current half-bridges, 43A peak | 3 dual-channel drivers powering 6 motors with active high-frequency PWM switching at 20 kHz. |
| Manipulator Servos (5x) | TowerPro MG996R Digital Servos | Metal-gear, 11 kgf-cm torque @ 6V, 50 Hz PWM | Articulates 4-DOF serial link manipulator plus 3-finger parallel-jaw gripper. Powered by dedicated 6V 10A buck rail. |

---

## 2. Mathematical & Kinematic Foundations

### 2.1 6WD Rocker-Bogie Differential Kinematics

The rover uses a 6-wheel rocker-bogie suspension with fixed wheel orientations driven as a differential skid-steer platform. Given commanded linear velocity $v$ and yaw rate $\omega$, with an effective track width $W = 0.55\text{ m}$:

$$v_L = v - \frac{\omega W}{2}, \quad v_R = v + \frac{\omega W}{2}$$

Target rotational velocities for the left and right wheel groups with wheel radius $r = 0.10\text{ m}$:

$$\omega_L = \frac{v_L}{r}, \quad \omega_R = \frac{v_R}{r}$$

Target motor shaft pulses per second based on the output encoder resolution $C = 39{,}524\text{ CPR}$:

$$f_L = \frac{\omega_L \cdot C}{2\pi}, \quad f_R = \frac{\omega_R \cdot C}{2\pi}$$

### 2.2 The Wheel-Scrub Problem & The Sole Heading Authority Law

In 6-wheel skid-steer drivetrains operating on high-friction competition turf, concrete, or carpet, instantaneous lateral wheel scrubbing shifts the instantaneous center of rotation (ICR) continuously. Calculating rover heading $\theta$ by integrating wheel speed differentials:

$$\theta_{\text{wheel}}(t) = \int_0^t \frac{v_R(\tau) - v_L(\tau)}{W_{\text{effective}}} d\tau$$

produces unbounded heading drift of $15^\circ$ to $35^\circ$ during a single 90-degree pivot turn. 

**Architectural Law**: Wheel encoders are strictly utilized for scalar longitudinal travel distance calculation. Rover heading $\theta$ is read exclusively from the BNO085 9-DOF fused IMU quaternion.

### 2.3 Two-Tier Localization Law

State estimation combines continuous dead-reckoning with discrete ground-truth checkpoint updates:

#### Tier 1: Continuous Dead-Reckoning (50 Hz)
- Linear velocity from 6-wheel encoder deltas:
  $$v = \frac{v_L + v_R}{2}$$
- Fused yaw angle extracted from BNO085 orientation quaternion $q = [q_w, q_x, q_y, q_z]^T$:
  $$\theta = \text{atan2}\left(2(q_w q_z + q_x q_y), 1 - 2(q_y^2 + q_z^2)\right)$$
- Planar coordinate propagation:
  $$x_{k+1} = x_k + v \cdot \Delta t \cdot \cos(\theta)$$
  $$y_{k+1} = y_k + v \cdot \Delta t \cdot \sin(\theta)$$

#### Tier 2: Event-Triggered Ground-Truth Reset
When visual perception decodes competition QR Checkpoint $i$ at known coordinates $(x_{\text{tag}, i}, y_{\text{tag}, i})$:

$$x \leftarrow x_{\text{tag}, i}, \quad y \leftarrow y_{\text{tag}, i}$$

Heading $\theta$ is preserved from the IMU to maintain smooth angular continuity and eliminate visual estimation noise.

### 2.4 Wheel Slip Ratio Metric

Terrain traction is continuously evaluated by comparing wheel-derived linear velocity against IMU accelerometer integration:

$$s = \frac{\|v_{\text{enc}} - v_{\text{imu}}\|}{v_{\text{enc}} + \epsilon}$$

When $s > 0.35$ for more than 300 ms, a `TRACTION_LOSS` state is signaled to clamp acceleration limits and prevent wheel trenching.

---

## 3. GPS-Denied 2D Occupancy Grid Mapping & Autonomous Homing

In GPS-denied environments (under foliage, within concrete structures, or under competition tents where GPS signals are jammed or banned), return-to-home (RTH) operations rely on real-time probabilistic occupancy mapping coupled with scan matching.

### 3.1 Log-Odds Occupancy Grid Formulation

The `occupancy_grid_mapping_node` maintains a 2D grid of size $20\text{ m} \times 20\text{ m}$ at $0.05\text{ m}$ (5 cm) resolution ($400 \times 400$ cells). Each cell $m_i$ stores the log-odds representation of occupancy:

$$l(m_i | z_{1:t}) = l(m_i | z_{1:t-1}) + l(m_i | z_t) - l_0$$

where:
- Prior probability $p_0 = 0.5 \implies l_0 = 0.0$
- Laser beam hit probability $p_{\text{hit}} = 0.78 \implies l_{\text{hit}} = \ln\left(\frac{0.78}{0.22}\right) \approx +1.26$
- Laser beam free-space pass probability $p_{\text{miss}} = 0.35 \implies l_{\text{miss}} = \ln\left(\frac{0.35}{0.65}\right) \approx -0.62$
- Log-odds bounds: $l_{\text{min}} = -4.0, \quad l_{\text{max}} = +5.0$

Probability of cell occupancy is recovered via logistic sigmoid:

$$p(m_i) = \frac{1}{1 + \exp(-l(m_i))}$$

### 3.2 Scan-to-Map Drift Mitigation

To correct for dead-reckoning drift accumulated during sharp turns or wheel slip, a correlative scan matcher evaluates candidate offsets $(\Delta x, \Delta y, \Delta\theta)$ in a local search neighborhood against prior occupied cells in the map:

$$S(\Delta x, \Delta y, \Delta\theta) = \sum_{k=1}^K l\left( \text{grid}\left( \mathbf{R}(\theta + \Delta\theta)\mathbf{p}_k + \mathbf{t} + [\Delta x, \Delta y]^T \right) \right)$$

The optimal translation and rotation offsets are low-pass filtered into the `map -> odom` transform broadcaster.

### 3.3 Autonomous Homing Path Planning

When Return-to-Home (RTH) is commanded or Stage 8 is completed:
1. Obstacle cells ($p(m_i) > 0.65$) are inflated by a $0.15\text{ m}$ safety cushion.
2. An 8-connected A* heuristic search plans the shortest collision-free path from the current rover coordinate $(x_t, y_t)$ back to the course origin $(0.0, 0.0)$.
3. The planned trajectory is published on `/homing_path` (`nav_msgs/msg/Path`) and visualised on the Ground Control Station console.

---

## 4. Artificial Potential Field (APF) Motion Planning

> **Update 2026-11-26:** the local planner is now a rollout (DWA/DWB-style) planner with world-frame obstacle memory, not APF. See `CLAUDE.md` section 4C and `docs/UPDATES.md` section 7. The APF material below is historical (it is the report's design).

The rover executes local obstacle avoidance using an Artificial Potential Field algorithm operating at 20 Hz.

### 4.1 Force Field Formulation

The total virtual force vector acting on the rover is the sum of attractive and repulsive components:

$$\vec{F}_{\text{total}} = \vec{F}_{\text{att}} + \sum_{j} \vec{F}_{\text{rep}, j}$$

#### Attractive Force
$$\vec{F}_{\text{att}} = k_{\text{att}} \cdot (\vec{p}_{\text{goal}} - \vec{p}_{\text{rover}})$$

#### Repulsive Force
For each obstacle $j$ within the influence threshold distance $d_0 = 1.8\text{ m}$:

$$\vec{F}_{\text{rep}, j} = \begin{cases} k_{\text{rep}} \left( \frac{1}{d_j} - \frac{1}{d_0} \right) \frac{1}{d_j^2} \hat{u}_{\text{rover} \to \text{obs}, j} & \text{if } d_j \le d_0 \\ 0 & \text{if } d_j > d_0 \end{cases}$$

### 4.2 Local Minima Mitigation (Escape Kick)

When obstacles symmetrically oppose the goal direction, $\vec{F}_{\text{att}}$ and $\vec{F}_{\text{rep}}$ cancel out:

$$\|\vec{F}_{\text{total}}\| < 0.05\text{ N} \quad \text{while} \quad \|\vec{p}_{\text{goal}} - \vec{p}_{\text{rover}}\| > 0.20\text{ m}$$

When this condition persists for $> 1.0\text{ s}$, the planner injects an orthogonal escape perturbation angle $\delta\theta \in [\pm 30^\circ, \pm 60^\circ]$ combined with a forward bias of $0.15\text{ m/s}$ for $1.5\text{ s}$, breaking the potential valley deadlock.

---

## 5. 4-DOF Analytical Inverse Kinematics

The onboard manipulator is a 4-degree-of-freedom serial arm with a 3-finger parallel-jaw gripper actuated by TowerPro MG996R metal-gear servos.

### 5.1 Arm Link Dimensions

| Link | Description | Dimension |
| :--- | :--- | :--- |
| $h_0$ | Base turntable height | $0.08\text{ m}$ (80 mm) |
| $L_1$ | Shoulder-to-elbow link length | $0.12\text{ m}$ (120 mm) |
| $L_2$ | Elbow-to-wrist link length | $0.15\text{ m}$ (150 mm) |
| $L_3$ | Wrist-to-end-effector length | $0.10\text{ m}$ (100 mm) |

### 5.2 Closed-Form Geometric Solution

Given target Cartesian end-effector coordinates $(X, Y, Z)$ and desired approach pitch angle $\phi$:

1. Base Turntable Angle ($\theta_1$):
   $$\theta_1 = \text{atan2}(Y, X)$$

2. Planar Projection & Wrist Position:
   $$r_{\text{target}} = \sqrt{X^2 + Y^2}$$
   $$r_{\text{wrist}} = r_{\text{target}} - L_3 \cos(\phi)$$
   $$z'_{\text{wrist}} = (Z - h_0) - L_3 \sin(\phi)$$

3. Planar Distance Squared ($d^2$):
   $$d^2 = r_{\text{wrist}}^2 + (z'_{\text{wrist}})^2$$

4. Reachability Verification:
   $$D = \frac{d^2 - L_1^2 - L_2^2}{2 L_1 L_2}$$
   If $|D| > 1.0$, the target coordinate is outside the arm reach envelope.

5. Elbow Joint Angle ($\theta_3$):
   $$\theta_3 = \text{atan2}\left(-\sqrt{1 - D^2}, D\right)$$

6. Shoulder Joint Angle ($\theta_2$):
   $$\beta = \text{atan2}(z'_{\text{wrist}}, r_{\text{wrist}})$$
   $$\gamma = \text{atan2}(L_2 \sin(\theta_3), L_1 + L_2 \cos(\theta_3))$$
   $$\theta_2 = \beta - \gamma$$

7. Wrist Joint Angle ($\theta_4$):
   $$\theta_4 = \phi - \theta_2 - \theta_3$$

---

## 6. Microcontroller Architecture & Binary Protocol

### 6.1 Dual-ESP32 Hardware Partitioning

```text
Raspberry Pi 5 Host
├── Hardware I2C-1 (/dev/i2c-1) ──────────> BNO085 9-DOF IMU (100 Hz Fusion)
├── USB CDC Serial (/dev/ttyESP32_MOTOR) ─> ESP32 Motor Controller (20 kHz PWM + 6 Encoders)
├── USB CDC Serial (/dev/ttyESP32_ARM) ───> ESP32 Manipulator Controller (5x MG996R Servos)
└── USB Direct (/dev/rplidar) ────────────> RPLiDAR C1 (2D 360-degree rangefinder)
```

#### Why Dedicated USB-UART vs. RPi 5 GPIO RX/TX
1. **Header UART Scarcity**: The RPi 5 40-pin header exposes only one primary hardware UART (`/dev/ttyAMA0` on GPIO 14/15) without conflicting with Bluetooth or internal peripherals. Driving two ESP32s on the header is impossible without multiplexers or unstable software bit-banging.
2. **Electrical Isolation**: Standard USB connections eliminate ground loops and shield the 3.3V Pi 5 GPIO pins from high-current motor transients and back-EMF spikes.
3. **Firmware Uploading**: PlatformIO can flash either controller independently (`pio run -t upload`) without manual boot-pin bridging.
4. **Deterministic Udev Symlinks**: Linux udev rules bind serial numbers to stable device names:
   - `/dev/ttyESP32_MOTOR`
   - `/dev/ttyESP32_ARM`
   - `/dev/rplidar`

### 6.2 Byte-Accurate Packet Specification

Packets are framed with start bytes, packet identifiers, length descriptors, payloads, and XOR checksums.

```text
[0xAA] [MSG_ID] [LEN] [PAYLOAD: LEN bytes] [CHECKSUM]
```

- `0xAA`: Framing preamble (1 byte)
- `MSG_ID`: Packet identifier (1 byte)
- `LEN`: Payload length in bytes (1 byte)
- `PAYLOAD`: Binary little-endian payload data
- `CHECKSUM`: Byte-wise XOR: `MSG_ID ^ LEN ^ PAYLOAD[0] ^ ... ^ PAYLOAD[LEN-1]`

#### Message ID Definitions

| ID | Direction | Name | Payload Structure |
| :--- | :--- | :--- | :--- |
| `0x01` | ESP32 -> Host | `EncoderState` | `uint32 seq` (4B), `int32 ticks[6]` (24B), `uint8 estop` (1B) |
| `0x02` | ESP32 -> Host | `ArmFeedback` | `float32 joints[4]` (16B), `uint8 gripper` (1B), `float32 current` (4B) |
| `0x10` | Host -> ESP32 | `CmdVel` | `float32 linear_x` (4B), `float32 angular_z` (4B) |
| `0x11` | Host -> ESP32 | `ArmCommand` | `float32 target_angles[4]` (16B), `uint8 gripper_state` (1B) |
| `0x20` | ESP32 -> Host | `IMUData` | `float32 q[4]` (16B), `float32 gyro[3]` (12B), `float32 accel[3]` (12B) |

#### Failsafe Watchdog
The motor controller implements an internal FreeRTOS 500 ms watchdog timer. If no valid `0x10` (`CmdVel`) frame is decoded within 500 ms, all 6 motor PWM outputs are instantly driven to 0 (neutral regenerative brake).

---

## 7. ROS 2 Workspace Structure & Node Contracts

```text
igvc_rover_ws/
├── src/
│   ├── igvc_msgs/             # Custom interfaces (ObstacleList, EncoderState, QRDetection, ArmCommand, etc.)
│   ├── igvc_bringup/          # Master launch files, parameter YAMLs, and Ground Control Station dashboard
│   ├── igvc_description/      # URDF / Xacro description of rocker-bogie chassis and 4-DOF manipulator
│   ├── igvc_localization/     # 50 Hz IMU dead-reckoning, 2D occupancy mapping, slip detection, QR resets
│   ├── igvc_perception/       # QR barcode decoding, directional sign classifiers, LiDAR obstacle clustering
│   ├── igvc_planning/         # APF local planner, local minima escape, master competition state machine
│   ├── igvc_control/          # ESP32 binary serial bridge, analytical 4-DOF arm IK solver service
│   └── igvc_simulation/       # Gazebo Harmonic world definitions, obstacle field models, URDF bridge
├── firmware/
│   ├── esp32_motor_controller/# PlatformIO C++ firmware for motor PWM, encoders, and active-low E-stop
│   ├── esp32_arm_controller/  # PlatformIO C++ firmware for 5x MG996R servos and grip current sensing
│   └── esp32_imu_bridge/      # PlatformIO C++ firmware for BNO085 I2C streaming (alternative bridge)
├── tools/
│   ├── tuning/                # Interactive keyboard-controlled live tuners (PID, Jogger, IK, APF)
│   ├── validation/            # Automated test battery and competition scoring verification suites
│   ├── flash_esp32.sh         # Shell script for automated PlatformIO firmware flashing
│   └── setup_udev_rules.sh    # Persistent Linux udev rule installer
└── docs/                      # Master architecture, wiring schematics, and hardware procurement guides
```

### Active Topic Data Contract

| Topic Name | Message Type | Rate | Purpose |
| :--- | :--- | :--- | :--- |
| `/encoder_state` | `igvc_msgs/msg/EncoderState` | 50 Hz | 6-channel motor encoder tick deltas and E-stop status |
| `/imu/data` | `sensor_msgs/msg/Imu` | 100 Hz | BNO085 orientation quaternion and angular velocity |
| `/scan` | `sensor_msgs/msg/LaserScan` | 10 Hz | 2D 360-degree laser range scan from RPLiDAR |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | 30 Hz | Raw RGB frames from CSI-2 camera |
| `/pose` | `geometry_msgs/msg/PoseStamped` | 50 Hz | Fused rover coordinates in odom frame |
| `/map` | `nav_msgs/msg/OccupancyGrid` | 2 Hz | Probabilistic 2D area occupancy grid map |
| `/homing_path` | `nav_msgs/msg/Path` | 2 Hz | Collision-free A* trajectory back to origin (0, 0) |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 20 Hz | Target linear ($v$) and angular ($\omega$) velocities |
| `/obstacle_list` | `igvc_msgs/msg/ObstacleList` | 10 Hz | Polar-to-Cartesian clustered 2D obstacle centroids |
| `/dynamic_obstacles`| `igvc_msgs/msg/ObstacleList` | 10 Hz | Tracked obstacles with non-zero estimated velocity |
| `/target_waypoint` | `geometry_msgs/msg/PoseStamped` | Event | Current navigation goal in world coordinate frame |
| `/arm_cmd` | `igvc_msgs/msg/ArmCommand` | Event | 4x joint target angles (rad) and gripper state |
| `/arm_feedback` | `igvc_msgs/msg/ArmFeedback` | 10 Hz | Measured joint positions, gripper state, grip current |
| `/qr_detection` | `igvc_msgs/msg/QRDetection` | Event | Decoded QR text, checkpoint ID, and tag center |
| `/checkpoint_correction` | `igvc_msgs/msg/CheckpointCorrection` | Event | Ground-truth coordinate reset $(x_{\text{tag}}, y_{\text{tag}})$ |
| `/slip_ratio` | `igvc_msgs/msg/SlipRatio` | 10 Hz | Calculated traction slip ratio metric |

---

## 8. Build, Calibration & Operation Guide

### 8.1 Software Prerequisites

Ensure ROS 2 Jazzy is installed on Ubuntu 24.04 LTS:

```bash
# Verify ROS 2 environment
source /opt/ros/jazzy/setup.bash
echo $ROS_DISTRO # Output: jazzy

# Install essential dependencies
sudo apt-get update && sudo apt-get install -y \
  ros-jazzy-rplidar-ros \
  ros-jazzy-v4l2-camera \
  ros-jazzy-cv-bridge \
  python3-pyzbar \
  libzbar0 \
  python3-pip \
  python3-serial \
  i2c-tools

# Install PlatformIO for firmware builds
pip install --user platformio
```

### 8.2 Building the Workspace

```bash
cd /home/mouse/igvc_rover_ws
source /opt/ros/jazzy/setup.bash

# Build all packages with symlink install
colcon build --symlink-install

# Source overlay
source install/setup.bash
```

### 8.3 Firmware Flashing

Plug each ESP32 into the RPi 5 via USB:

```bash
# Flash Motor Controller
cd /home/mouse/igvc_rover_ws/firmware/esp32_motor_controller
~/.local/bin/pio run -t upload

# Flash Manipulator Controller
cd /home/mouse/igvc_rover_ws/firmware/esp32_arm_controller
~/.local/bin/pio run -t upload
```

### 8.4 Installing Persistent Udev Symlinks

```bash
sudo bash /home/mouse/igvc_rover_ws/tools/setup_udev_rules.sh
sudo udevadm control --reload-rules && sudo udevadm trigger
```

---

## 9. Interactive Tuning Suites & Ground Control Station

### 9.1 Keyboard CLI Tuning Suites (`tools/tuning/`)

For rapid field calibration over SSH without a graphical desktop, run the interactive terminal tuner menu:

```bash
python3 tools/tuning/tuner_menu.py
```

- **Motor Velocity PID Tuner (`interactive_pid_tuner.py`)**:
  - Live keyboard adjustments: `q/a` (Kp), `w/s` (Ki), `e/d` (Kd)
  - Speed pulse test: `Space` triggers a 2-second speed step
  - Real-time ASCII velocity response gauge
- **Manipulator Arm Jogger (`interactive_arm_jogger.py`)**:
  - Joint jog hotkeys: `1/q` (Base), `2/w` (Shoulder), `3/e` (Elbow), `4/r` (Wrist)
  - Gripper toggle: `g`
  - Preset position memory: `p` (pickup), `s` (stow), `c` (custom save)
- **Cartesian Inverse Kinematics Tuner (`interactive_arm_ik_tuner.py`)**:
  - Adjust target end-effector coordinates: `X`, `Y`, `Z`, `Pitch`
  - Analytical equation solver output with reachability boundary checks
- **APF Motion Planner Tuner (`interactive_apf_tuner.py`)**:
  - Adjust gains: `k_att`, `k_rep`, influence radius `d0`
  - Manual local minima escape injection: `k`

### 9.2 Hallmark Web Ground Control Station (`dashboard_node.py`)

A standalone web application served by ROS 2 Jazzy on port 8080:

```bash
ros2 run igvc_bringup dashboard_node
```

Access from any browser on the local network at `http://<rover-ip>:8080`.

#### Hallmark Design Compliance
- Zero external CDN or internet dependencies.
- Zero emojis: Clean vector inline SVGs for all controls, D-pads, signals, and presets.
- CSS color tokens declared at `:root` using high-contrast dark console palette.
- Accessible keyboard navigation and strict `:focus-visible` styling.
- Live 2D Occupancy Grid map canvas with real-time obstacle overlay, rover footprint, and A* return-to-home path.
- 4-tab operator deck:
  1. **Teleop**: Autonomous/Manual mode switch, 6WD D-pad controls, quick arm presets.
  2. **PID Tuner**: Motor velocity gains, test step pulses, encoder tick readouts.
  3. **Arm & IK**: 4-DOF joint position sliders, gripper current monitor, Cartesian IK solver.
  4. **APF Nav**: Potential field attraction/repulsion gains, manual escape kick trigger.

---

## 10. Automated Validation & Competition Scoring Battery

To ensure zero software faults before deployment, run the validation battery:

```bash
# 1. Complete static code check (guardrails, ROS 2 syntax, ESP32 code rules)
python3 tools/validation/validate_workspace.py

# 2. Stage-by-stage progression verifications
python3 tools/validation/stage_01_basic_movement.py
python3 tools/validation/stage_02_advance_movement.py
python3 tools/validation/stage_03_localisation.py
python3 tools/validation/stage_04_vision.py

# 3. Vision stress test suite (harsh outdoor glare, tunnel, shadows, occlusions)
python3 tools/validation/verify_vision_stress_suite.py

# 4. Mechanics, motor torque, battery discharge, and thermal audit
python3 tools/validation/verify_physics_electrical.py

# 5. Competition scoring benchmarks
python3 tools/validation/verify_poc_round_suite.py       # Validates 100/100 marks criteria
python3 tools/validation/verify_grand_finale_suite.py    # Validates 110/110 marks criteria
```

---

## 11. License & Maintainers

- **Competition**: GUJCOST Robofest 6.0 — IGVC Senior Category
- **Author & Maintainer**: Himay Shah (Nirma University)
- **License**: MIT License
