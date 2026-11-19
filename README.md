# GUJCOST Robofest 6.0 — IGVC Autonomous Rover Workspace
> **High-Performance ROS 2 Jazzy & ESP32 Embedded Architecture**
> Built for the Intelligent Ground Vehicle Competition (IGVC) Senior Category.
> 6WD Rocker-Bogie Chassis | 4-DOF Manipulator | Dual ESP32 Core | Raspberry Pi 5 Compute.

---

## 📚 Comprehensive Documentation Index

Whether you are a new team member setting up the rover for the first time or a robotics software engineer modifying control laws, refer to these guides:

| Guide / Manual | Target Audience | What it Covers |
| :--- | :--- | :--- |
| **[Master System Guide](docs/COMPLETE_SYSTEM_GUIDE.md)** | **Everyone (Beginner to Pro)** | Complete end-to-end blueprint: kinematics, software stack, vision pipeline, how-to-run, developer cheatsheet, and field troubleshooting. |
| **[System Architecture](docs/architecture.md)** | Software Engineers | Node computation graphs, QoS reliability contracts, 50 Hz state estimation, and FSM lifecycle transitions. |
| **[Wiring & Power Blueprint](docs/wiring_guide.md)** | Electrical / Hardware Team | 4S LiFePO4 battery distribution, buck converters, fuse ratings, wire gauges, star-grounding, and pinout tables. |
| **[ESP32 Serial Protocol](docs/esp32_protocol.md)** | Embedded / Firmware Devs | Byte-accurate UART frame specification, XOR checksums, C structs, and 500ms watchdog failsafe. |
| **[Hardware Procurement Guide](docs/hardware_procurement_guide.md)** | Project Leads & Builders | Exact vendor links (Robokits, Robu, Flyrobo), motor torque ratings, BTS7960 drivers, and LiDAR specifications. |

---

## 🚀 Physical Hardware Architecture

| Component | Hardware Present | Critical System Function |
| :--- | :--- | :--- |
| **Compute Core** | **Raspberry Pi 5 (16GB RAM, aarch64)** | Runs ROS 2 Jazzy, OpenCV perception, APF planning, and task state machine (**NO CUDA / NO GPU**). |
| **Motor & Arm MCU** | **ESP32-WROOM-32D** | 20 kHz LEDC PWM for BTS7960 drivers, 6x encoder counting, 5x arm servos, active-low E-stop. |
| **IMU Bridge MCU** | **ESP32-WROOM-32D** | Dedicated 400 kHz I2C master streaming BNO085 9-DOF fused quaternions at 100 Hz. |
| **IMU Sensor** | **Hillcrest BNO085 9-DOF** | Fused game-rotation vector: **Sole heading authority** for outdoor dead-reckoning. |
| **Primary LiDAR** | **Slamtec RPLiDAR (C1/M1/R2)** | 2D 360° laser range scans at 10 Hz for obstacle avoidance and narrow corridor centering. |
| **Onboard Camera** | **RPi Camera Module 3 Wide** | 102° FoV RGB sensor for multi-stage QR checkpoint decoding and traffic sign recognition. |
| **Drive Motors (6x)**| **Rhino RMCS-5030 Geared DC** | 12V planetary motors (60 RPM, 40 kgf·cm) with 39,524 CPR quadrature encoders. |
| **Motor Drivers (3x)**| **Dual BTS7960 43A H-Bridges** | High-power dual H-bridges driving 6 channels with independent left/right speed control. |
| **Robotic Arm** | **4-DOF Serial Arm + Gripper** | 5x TowerPro MG996R metal-gear servos actuated via closed-form analytical inverse kinematics. |

---

## ⚡ Quick Start & Verification

### 1. Build the Workspace
```bash
cd /home/mouse/igvc_rover_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### 2. Verify Complete System (Zero-Error Guardrail)
```bash
# 1. Static codebase validation
python3 tools/validation/validate_workspace.py

# 2. Complete 4-stage progression checks
python3 tools/validation/stage_01_basic_movement.py
python3 tools/validation/stage_02_advance_movement.py
python3 tools/validation/stage_03_localisation.py
python3 tools/validation/stage_04_vision.py

# 3. Vision extreme outdoor stress battery (Tunnel, Glare, Split-Shadows, Occlusions)
python3 tools/validation/verify_vision_stress_suite.py

# 4. Physical mechanics, torque, battery runtime, and electrical load audit
python3 tools/validation/verify_physics_electrical.py

# 5. Competition Batteries: PoC Round (100 Marks) & Grand Finale (110 Marks)
python3 tools/validation/verify_poc_round_suite.py
python3 tools/validation/verify_grand_finale_suite.py
```

### 3. Launching on Rover Hardware
```bash
# Launch entire system (Hardware bridge, Sensors, Localization, Perception, Planning)
ros2 launch igvc_bringup rover_bringup.launch.py

# Launch sensors only
ros2 launch igvc_bringup sensors.launch.py

# Teleoperation test
ros2 launch igvc_bringup teleop.launch.py
```

### 4. Launching in Gazebo Simulation
```bash
ros2 launch igvc_simulation simulation.launch.py
```

---

## 🛠️ Repository Directory Index

```text
igvc_rover_ws/
├── src/
│   ├── igvc_msgs/             # ROS 2 interface definitions (ObstacleList, EncoderState, QRDetection, etc.)
│   ├── igvc_bringup/          # Master system launch files, sensor launches, checkpoint map YAML
│   ├── igvc_description/      # URDF/Xacro robot model, RViz visualization, rocker-bogie kinematics
│   ├── igvc_localization/     # 50 Hz IMU dead-reckoning, QR drift correction, wheel-slip detector
│   ├── igvc_perception/       # Multi-stage QR/sign perception, 2D LiDAR clustering, dynamic tracker
│   ├── igvc_planning/         # Artificial Potential Field (APF) local planner, master task FSM
│   ├── igvc_control/          # ESP32 binary UART bridge, 4-DOF arm inverse kinematics solver
│   └── igvc_simulation/       # Gazebo Harmonic simulation arena and bridge configuration
├── firmware/
│   ├── esp32_motor_controller/# PlatformIO C++ firmware for motor PWM, encoders, arm servos, E-stop
│   ├── esp32_imu_bridge/      # PlatformIO C++ firmware for BNO085 100 Hz I2C-to-USB serial stream
│   └── esp32_arm_controller/ # PlatformIO firmware for standalone manipulator arm testing
├── tools/
│   ├── validation/            # Comprehensive stage-by-stage and competition test suites
│   ├── flash_esp32.sh         # Push-button PlatformIO firmware flashing utility
│   └── setup_udev_rules.sh    # Persistent Linux udev symlinks (/dev/rplidar, /dev/ttyUSB_MOTOR)
└── docs/                      # Master manuals, architecture, wiring, protocol, procurement guides
```
