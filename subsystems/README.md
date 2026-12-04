# IGVC Rover: Subsystem Bringup & Commissioning Architecture

This directory houses the **modular, isolated subsystem bringup suite** for the GUJCOST Robofest 6.0 IGVC Rover.

Rather than launching the entire complex ROS 2 graph simultaneously—which can obscure hardware faults and collude error messages—each subsystem is decoupled into its own dedicated directory with:
1. **Isolated Launch Files**: Launch ONLY that subsystem's hardware interface and direct node.
2. **Independent Test & Diagnostic Scripts**: Standalone tools to verify sensor streams, calibration, or motor responses without spinning up the rest of the stack.
3. **Hardware Wiring & Bringup Guides**: Physical pinouts, electrical rails, common pitfalls, and pass/fail criteria.

---

## Directory Index & Commissioning Order

| Subsystem Directory | Subsystem Name | Core Hardware / Nodes | Launch Command | Test Command |
| :--- | :--- | :--- | :--- | :--- |
| [`01_power_and_serial/`](file:///home/mouse/igvc_rover_ws/subsystems/01_power_and_serial/README.md) | **Power & Serial Bus** | 12V / 5V rails, udev rules, USB hubs | *N/A (Hardware power on)* | `python3 check_serial_ports.py` |
| [`02_motor_drive/`](file:///home/mouse/igvc_rover_ws/subsystems/02_motor_drive/README.md) | **6WD Motor Drive** | 3× BTS7960, 6× RMCS-5030, Arduino Mega | `ros2 launch subsystems/02_motor_drive/bringup_motors.launch.py` | `python3 test_wheel_spin.py` |
| [`03_imu_bno085/`](file:///home/mouse/igvc_rover_ws/subsystems/03_imu_bno085/README.md) | **BNO085 9-DOF IMU** | BNO085 I2C / Arduino Mega | `ros2 launch subsystems/03_imu_bno085/bringup_imu.launch.py` | `python3 test_imu_stream.py` |
| [`04_lidar_rplidar/`](file:///home/mouse/igvc_rover_ws/subsystems/04_lidar_rplidar/README.md) | **RPLiDAR 2D 360°** | RPLiDAR C1/M1/R2, `sllidar_ros2` | `ros2 launch subsystems/04_lidar_rplidar/bringup_lidar.launch.py` | `python3 test_lidar_ranges.py` |
| [`05_camera_vision/`](file:///home/mouse/igvc_rover_ws/subsystems/05_camera_vision/README.md) | **Camera Perception** | RPi Cam 3 Wide / USB, OpenCV | `ros2 launch subsystems/05_camera_vision/bringup_camera.launch.py` | `python3 test_camera_stream.py` |
| [`06_arm_manipulator/`](file:///home/mouse/igvc_rover_ws/subsystems/06_arm_manipulator/README.md) | **Robotic Arm & Claws** | 5× MG996R servos, Arduino Mega | `ros2 launch subsystems/06_arm_manipulator/bringup_arm.launch.py` | `python3 test_arm_jogger.py` |
| [`07_localization_fusion/`](file:///home/mouse/igvc_rover_ws/subsystems/07_localization_fusion/README.md) | **Localization Fusion** | 50 Hz Dead-reckoning & QR reset | `ros2 launch subsystems/07_localization_fusion/bringup_localization.launch.py` | `python3 test_odometry_tape.py` |
| [`08_navigation_planning/`](file:///home/mouse/igvc_rover_ws/subsystems/08_navigation_planning/README.md) | **APF Motion Planner** | Potential field avoidance, State Machine | `ros2 launch subsystems/08_navigation_planning/bringup_planner.launch.py` | `python3 test_apf_forces.py` |
| [`09_full_system/`](file:///home/mouse/igvc_rover_ws/subsystems/09_full_system/README.md) | **Full Integration** | Master runner & 14-topic audit | `ros2 launch igvc_bringup rover_bringup.launch.py` | `python3 staged_bringup_manager.py` |

---

## Golden Rules of Modular Bringup

1. **Never skip stages**: Always verify Power and Ground (Part 01) before driving motors (Part 02) or powering delicate 3.3V sensors (Part 03).
2. **Keep wheels off the ground**: Elevate the chassis on a wooden stand during motor and servo testing until direction and emergency stops are confirmed.
3. **Log rosbags on every outdoor run**: In Part 09, always run `ros2 bag record` to capture empirical telemetry for continuous offline tuning.
