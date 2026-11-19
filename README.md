# IGVC Autonomous Rover — ROS 2 Jazzy Workspace

High-performance, modular ROS 2 Jazzy workspace and embedded firmware for an autonomous competition rover designed for the **Intelligent Ground Vehicle Competition (IGVC)**.

---

## 🚀 Hardware Architecture

| Component | Specification | Function / Interface |
| :--- | :--- | :--- |
| **Main Compute** | Raspberry Pi 5 (16 GB RAM, Quad Cortex-A76 @ 2.4 GHz, Ubuntu 24.04 Noble) | Runs ROS 2 Jazzy, high-level planning, perception, navigation |
| **Low-Level Controller** | ESP32-WROOM-32D (Dual-core 240 MHz) | Hardware PID motor control, 6x encoder counting, servo arm IK actuation, E-stop monitoring |
| **IMU Bridge** | Dedicated ESP32-WROOM-32D | BNO085 9-DOF IMU reading @ 100 Hz over I2C, streaming quaternions over USB-Serial |
| **Primary Lidar** | RPLiDAR C1 / M1 / R2 (USB Serial) | 2D 360° laser scanning for obstacle avoidance and local mapping |
| **IMU** | CEVA / Hillcrest BNO085 9-DOF IMU | Hardware-fused orientation, quaternion output, dynamic heading |
| **Camera** | USB Global Shutter / High-FPS Webcam (e.g., e-CON Systems e-CAM24_CUR) | QR checkpoint detection (pyzbar/OpenCV) and sign detection (YOLOv8-nano) |
| **Drive Motors** | 6× RMCS-5030 Geared Planetary DC Motors | High-torque 6-wheel drive with 39,524 CPR optical quadrature encoders |
| **Motor Drivers** | 3× Dual BTS7960 43A High-Power H-Bridges | 24V PWM motor drive (Left front/mid/rear, Right front/mid/rear) |
| **Manipulator** | 4-DOF Robotic Arm + Gripper (5× MG996R Servos) | Payload acquisition and manipulation in competition zones |
| **Chassis** | Rocker-Bogie Suspension | 6-wheel skid-steer traversing uneven outdoor terrain |

---

## 📁 Repository Structure

```text
/home/mouse/igvc_rover_ws/
├── src/
│   ├── igvc_msgs/             # Custom ROS 2 interface definitions (C++ / IDL)
│   ├── igvc_bringup/          # Master launch files, sensor launches, system YAML configs
│   ├── igvc_description/      # URDF/Xacro robot model, RViz visualization
│   ├── igvc_localization/     # Dead-reckoning pose estimator, QR correction, slip detector
│   ├── igvc_perception/       # 2D Lidar clustering, Camera QR/YOLO, dynamic obstacle tracking
│   ├── igvc_planning/         # APF path planner, competition task state machine
│   └── igvc_control/          # ESP32 USB serial bridge node, 4-DOF arm IK solver
├── firmware/
│   ├── esp32_motor_controller/# PlatformIO firmware for drive motors, encoders, arm, E-stop
│   └── esp32_imu_bridge/      # PlatformIO firmware for BNO085 I2C-to-USB serial stream
├── tools/                     # Setup, calibration, udev rules, and diagnostic scripts
├── docs/                      # Hardware wiring, topic dictionaries, protocols, recommendations
└── requirements.txt           # Python dependencies for perception and kinematics
```

---

## ⚡ Quick Start

### 1. Build ROS 2 Packages
```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

### 2. Launching the Rover
```bash
# Launch entire system (Hardware bridge, Sensors, Localization, Perception, Planning)
ros2 launch igvc_bringup rover_bringup.launch.py

# Launch sensors only
ros2 launch igvc_bringup sensors.launch.py

# Teleoperation test
ros2 launch igvc_bringup teleop.launch.py
```

### 3. Flash ESP32 Firmware
```bash
./tools/flash_esp32.sh motor
./tools/flash_esp32.sh imu
```
