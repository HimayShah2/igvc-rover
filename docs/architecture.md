# System Architecture — IGVC Autonomous Rover

## 1. High-Level Compute Topology
- **Raspberry Pi 5 (16GB)**: ROS 2 Jazzy, High-Level Perception, APF Motion Planning, 2-Tier Pose Estimation, FSM State Machine.
- **ESP32 #1 (Motor Controller)**: Closed-loop velocity PID, 6x encoder interrupts, BTS7960 H-Bridge PWM, 4-DOF arm servos, hardware E-Stop.
- **ESP32 #2 (IMU Bridge)**: BNO085 9-DOF IMU over 400kHz I2C, streaming quaternion & gyro data over USB-UART at 100 Hz.
- **RPLiDAR C1/M1/R2**: Direct USB connection to RPi 5, emitting 2D scans at 10 Hz.
