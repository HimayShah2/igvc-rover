# AGENTS.md — IGVC Autonomous Rover Ground Truth & Guardrails
> **CRITICAL DIRECTIVE**: You are working on the GUJCOST Robofest 6.0 IGVC Rover project.
> Every agent, LLM, or pair-programmer operating in this repository MUST strictly abide by the rules, hardware constraints, data contracts, and verification protocols in this file.
> Zero hallucination is tolerated. Do not invent hardware, do not assume GPU availability, do not mix ROS 1 and ROS 2, and do not make up APIs.

---

## 1. HARDWARE REALITY MANIFEST (FROZEN)

| Subsystem | Specified in Original Report | **Actual Physical Hardware Present** | Critical Constraints & Implications |
| :--- | :--- | :--- | :--- |
| **Compute** | Jetson Orin Nano 8GB | **Raspberry Pi 5 (16GB RAM, aarch64)** | **NO CUDA / NO NVIDIA GPU**. All inference (YOLOv8-nano, OpenCV) runs on 4-core Cortex-A76 CPU or optional NPU (Hailo-8L). Never write CUDA/TensorRT code. |
| **OS & Middleware** | Ubuntu 22.04 / Humble | **Ubuntu 24.04.5 LTS (Noble Numbat) / ROS 2 Jazzy Jalisco** | Python 3.12 default (NO `distutils`). ROS 2 Jazzy packages only (`ros-jazzy-*`). Use `ament_python` and `ament_cmake`. |
| **Microcontroller (Low-level)** | STM32G474RE | **Multiple ESP32-WROOM-32** (USB-Serial) | Dual-core Tensilica Xtensa @ 240MHz. 520KB SRAM. GPIO34-39 are INPUT-ONLY (no PWM). Arduino Core 3.x / FreeRTOS. No `analogWrite` (use `ledcWrite`). |
| **IMU** | BNO085 breakout | **BNO085 9-DOF** (I2C interface) | Connected via I2C to dedicated ESP32 IMU Bridge (Address: `0x4A`, ALT: `0x4B`). Onboard Sensor Hub fusion outputs stable quaternions. |
| **LiDAR** | RPLiDAR (C1/M1/R2) | **RPLiDAR C1/M1/R2** (USB direct to RPi 5) | 2D 360° laser rangefinder. Appears as `/dev/ttyUSB*` (udev aliased to `/dev/rplidar`). |
| **Camera** | Chassis camera | **To Be Procured** (RPi Camera Module 3 Wide recommended) | Currently simulated or USB webcam stub. Procure 102° Wide FoV CSI-2 cam to prevent USB bus saturation. |
| **Motors** | 6× RMCS-5030 Planetary | 6× RMCS-5030 Planetary Geared DC | 12V, 60 RPM no-load, 40 kgf·cm rated, **39,524 CPR** quadrature encoder on output shaft. |
| **Motor Drivers** | 3× BTS7960 Dual H-Bridge | 3× BTS7960 (43A peak/channel) | 6 channels driven by ESP32 PWM (20 kHz frequency). |
| **Arm Servos** | 5× MG996R Digital Servos | 5× MG996R (4-DOF serial arm + 3-finger gripper) | Driven by 50 Hz PWM from ESP32. Separate 5V/6V buck converter rail. |
| **Drive Kinematics** | Rocker-Bogie 6WD | Rocker-Bogie 6-Wheel Skid-Steer | Skid-steer lateral scrub causes wheel odometry heading drift. **IMU is the SOLE heading authority**. Wheel encoders provide distance only. |

---

## 2. THE CARDINAL ANTI-HALLUCINATION RULES

### Rule A: Never Hallucinate Hardware or Runtimes
1. **RPi 5 has NO GPU**: Never write `device="cuda"`, `torch.cuda.is_available()`, or TensorRT pipelines. YOLOv8 must run with PyTorch CPU or ONNX Runtime CPU (`yolov8n.onnx` or `yolov8n_ncnn_model`).
2. **ESP32 is NOT Linux**: Do not write POSIX threads, file I/O, or ROS 2 client libraries expecting full Linux OS on ESP32. ESP32 runs bare-metal FreeRTOS/Arduino.
3. **GPIO34 to GPIO39 on ESP32 are strictly INPUT-ONLY**: Never use them for motor PWM or servo signals.
4. **No `analogWrite()` on ESP32**: Use ESP32 LEDC PWM API: `ledcAttach(pin, freq, resolution)` and `ledcWrite(pin, duty)`.
5. **No `distutils` in Python 3.12**: Ubuntu 24.04 uses Python 3.12 where `distutils` is completely removed. Always use `setuptools`.

### Rule B: ROS 2 Jazzy Strict Syntax Guardrails
1. **Build Types**:
   - Python packages: `<build_type>ament_python</build_type>` in `package.xml`, driven by `setup.py` + `setup.cfg` + empty `resource/<package_name>` marker.
   - Interface / C++ packages: `<build_type>ament_cmake</build_type>` in `package.xml`, driven by `CMakeLists.txt`.
2. **Package XML Version**: Always `<package format="3">`.
3. **No ROS 1 Contamination**:
   - NEVER import `rospy`, `catkin`, `catkin_pkg`, or `roslaunch`.
   - NEVER write `.launch` XML files. All launch files are Python: `<name>.launch.py` with `generate_launch_description()`.
   - In launch files, use `Node(package=..., executable=..., name=...)`. NEVER use `node_executable` or `type=`.
4. **Executable Registration**: In `setup.py`, all Python nodes MUST be registered under `entry_points['console_scripts']`:
   ```python
   'console_scripts': [
       'pose_estimator_node = igvc_localization.pose_estimator_node:main',
   ],
   ```
5. **Node Lifecycle**: Every node must cleanly implement:
   ```python
   def main(args=None):
       rclpy.init(args=args)
       node = MyNode()
       try:
           rclpy.spin(node)
       except KeyboardInterrupt:
           pass
       finally:
           node.destroy_node()
           rclpy.shutdown()
   ```

---

## 3. TOPIC & MESSAGE DATA CONTRACT (FROZEN)

All nodes must communicate using these precise topic names and types. No unauthorized topics.

| Topic Name | Message Type | Pub Node | Sub Node(s) | Rate | Purpose |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `/encoder_state` | `igvc_msgs/msg/EncoderState` | `serial_bridge_node` | `pose_estimator_node` | 50 Hz | 6× motor tick deltas, seq counter, E-stop state |
| `/imu/data` | `sensor_msgs/msg/Imu` | `serial_bridge_node` | `pose_estimator_node`, `slip_detector_node` | 100 Hz | Direct BNO085 orientation quaternion & angular vel |
| `/scan` | `sensor_msgs/msg/LaserScan` | `rplidar_node` | `lidar_obstacle_node` | 10 Hz | 2D 360° laser range scan |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | `camera_driver` | `camera_node` | 15–30 Hz | Raw RGB frames for QR and traffic sign detection |
| `/pose` | `geometry_msgs/msg/PoseStamped`| `pose_estimator_node`| `local_planner_node`, `task_state_machine_node`| 50 Hz | Continuous fused rover pose in world/odom frame |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `local_planner_node` | `serial_bridge_node` | 10–20 Hz | Target linear ($v$) and angular ($\omega$) velocity |
| `/obstacle_list` | `igvc_msgs/msg/ObstacleList` | `lidar_obstacle_node`| `local_planner_node`, `dynamic_obstacle_node` | 10 Hz | Polar-to-Cartesian clustered 2D obstacle centroids |
| `/dynamic_obstacles`| `igvc_msgs/msg/ObstacleList` | `dynamic_obstacle_node`| `task_state_machine_node` | 10 Hz | Moving obstacles with non-zero tracked velocity |
| `/target_waypoint` | `geometry_msgs/msg/PoseStamped`| `task_state_machine` | `local_planner_node` | Event | Current target navigation goal in world frame |
| `/arm_cmd` | `igvc_msgs/msg/ArmCommand` | `task_state_machine` | `serial_bridge_node` | Event | 4× joint target angles (rad) + gripper state |
| `/arm_feedback` | `igvc_msgs/msg/ArmFeedback` | `serial_bridge_node` | `task_state_machine` | 10 Hz | Measured joint angles, gripper state, grip current |
| `/qr_detection` | `igvc_msgs/msg/QRDetection` | `camera_node` | `checkpoint_correction_node` | Event | Decoded QR text, tag coordinates, checkpoint ID |
| `/checkpoint_correction` | `igvc_msgs/msg/CheckpointCorrection` | `checkpoint_correction_node` | `pose_estimator_node` | Event | Absolute ground-truth position reset $(x_{tag}, y_{tag})$ |
| `/slip_ratio` | `igvc_msgs/msg/SlipRatio` | `slip_detector_node` | `task_state_machine` | 10 Hz | Metric $s = \frac{\|v_{enc} - v_{imu}\|}{v_{enc} + \epsilon}$ for terrain caution |
| `/lane_offset` | `geometry_msgs/msg/Vector3` | `lane_estimator_node` / `camera_node` | `local_planner_node` | 15–30 Hz | Lateral lane offset (`x`), heading error (`y`), confidence (`z` in `[0, 1]`) |
| `/lane_offset_v2` | `geometry_msgs/msg/Vector3` | `lane_estimator_node` | `local_planner_node` | 20 Hz | Colour-agnostic lane cue: `x` lateral offset (m, + = rover left of centre), `y` heading error (rad, + = pointing left of lane), `z` confidence `[0, 1]`. Planner default `lane_topic`; used as a soft goal shift only (LiDAR rollouts keep the veto) |
| `/estop` | `std_msgs/msg/Bool` | safety / test harness | `simulated_esp32_bridge` / `serial_bridge_node` | Event | Software/hardware E-stop latch (`True` = latched brake, `False` = clear) |
| `/odometry/filtered_own` | `nav_msgs/msg/Odometry` | `pose_estimator_node` | downstream EKF / diagnostics | 50 Hz | Fused 2D pose + twist with covariances |
| `/speed_limit` | `std_msgs/msg/Float32` | `task_state_machine_node` | `local_planner_node` | Event | Active speed cap in m/s (`<= 0` means no limit) |
| `/target_heading` | `geometry_msgs/msg/Vector3` | `task_state_machine_node` (parking) / test harness | `local_planner_node` | Event, latched | Final heading wanted at a waypoint: `x`,`y` = the waypoint it applies to, `z` = yaw (rad, odom frame). The planner turns on the spot to it once inside the goal tolerance. Absent/other waypoints = no heading requirement |

---

## 4. MATHEMATICAL & KINEMATIC TRUTH

### A. 6WD Skid-Steer Differential Kinematics
Given commanded linear velocity $v$ and angular velocity $\omega$, with effective track width $W$:
$$v_L = v - \frac{\omega W}{2}, \quad v_R = v + \frac{\omega W}{2}$$
Target motor shaft rotational speed ($\text{rad/s}$) with wheel radius $r$:
$$\omega_{L} = \frac{v_L}{r}, \quad \omega_{R} = \frac{v_R}{r}$$

### B. Proprietary Two-Tier Pose Estimation Law
1. **Continuous Dead-Reckoning (50 Hz)**:
   - Average wheel linear velocity: $v = \frac{v_L + v_R}{2}$
   - Heading $\theta$: read **DIRECTLY** from BNO085 fused yaw: $\theta = \theta_{\text{IMU}}$
   - State propagation:
     $$x_{k+1} = x_k + v \cdot \Delta t \cdot \cos(\theta)$$
     $$y_{k+1} = y_k + v \cdot \Delta t \cdot \sin(\theta)$$
   *(Never integrate $\omega_{\text{wheel}}$ for heading due to unknown instantaneous center of rotation and lateral scrub).*
2. **Event-Triggered Checkpoint Reset**:
   When Checkpoint $i$ QR code is scanned:
   $$x \leftarrow x_{\text{tag}, i}, \quad y \leftarrow y_{\text{tag}, i}$$
   Heading $\theta$ is **NOT** reset to avoid introducing visual observation noise into the stable fused IMU attitude.

### C. Local Motion Planning (rollout planner — replaced APF on 2026-11-26)
The local planner (`local_planner_node`) is a **sample-and-score rollout planner** (Dynamic-Window / Nav2-DWB family). APF is retired: it traps in local minima, oscillates between obstacles and ignores footprint and speed limits.
Every cycle (10 Hz) it:
1. Keeps LiDAR obstacles in a **world-frame memory** (30 s; an entry is dropped only when the LiDAR can see that spot and reports nothing). The mounted LiDAR has a partial 160° field of view, so obstacles beside the body must not be forgotten.
2. Rolls out constant-$(v,\omega)$ arcs over a 3 s horizon ($v \le 0.6$ m/s, $|\omega| \le 1.4$ rad/s).
3. Rejects arcs whose swept **0.954 × 0.733 m footprint** comes within the 0.07 m safety margin of an obstacle, or that cannot stop ($a = 0.8$ m/s²) before the contact point.
4. Chooses the arc with the best score: goal progress + end-heading error + clearance + speed − steering change; a truncated arc is penalised.
5. If it makes <0.15 m of progress for 6 s it drives to a temporary **escape waypoint** (60–100° off the goal bearing, 3.5 s). Planned next: a rolling-grid A\* over the same memory for true dead ends.
Wheel odometry still gives distance only; the IMU is the sole heading authority (section B). Test it with `tools/validation/robust/s1_navigation.py`.

---

## 5. ESP32 UART PROTOCOL (BYTE-ACCURATE)

Frame layout: `[0xAA] [MSG_ID] [LEN] [PAYLOAD...] [CHECKSUM]`
- `START_BYTE` = `0xAA` (1 byte)
- `MSG_ID` = 1 byte (`0x01`: EncoderState, `0x02`: ArmFeedback, `0x10`: CmdVel, `0x11`: ArmCmd, `0x20`: IMUData)
- `LEN` = Payload length in bytes (1 byte)
- `PAYLOAD` = `LEN` bytes (little-endian binary representation)
- `CHECKSUM` = 1 byte: XOR of `MSG_ID ^ LEN ^ PAYLOAD[0] ^ ... ^ PAYLOAD[LEN-1]`

### Heartbeat & Failsafe:
The ESP32 firmware **MUST** implement a 500ms watchdog on `0x10` (`/cmd_vel`). If no valid motion packet is received within 500ms, the ESP32 automatically sets all 6 motor PWM outputs to 0 (neutral brake).

---

## 6. VERIFICATION PROTOCOL ("Done Means It Ran")

1. **Static Validation**: Run `python3 tools/validation/validate_workspace.py` before every commit. Zero errors allowed.
2. **Build Validation**:
   ```bash
   source /opt/ros/jazzy/setup.bash
   colcon build --symlink-install
   ```
   Must compile with 0 warnings/errors.
3. **Execution Validation**:
   Never claim a node or pipeline works without proving it:
   - Check topics: `ros2 topic list`
   - Check rates: `ros2 topic hz /topic_name`
   - Check output: `ros2 topic echo /topic_name --once`
4. **Use Installed Skills**:
   Use the verified skills in `.agents/skills/` (`ros2-development`, `ros2-troubleshooting`, `ros2-microros`) for standard workflows and runtime diagnostics.
