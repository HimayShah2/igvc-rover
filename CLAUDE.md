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
| **Microcontroller (Low-level)** | STM32G474RE | **One Arduino Mega 2560** (ATmega2560, USB-Serial) replacing the ESP32 boards (decision 2026-11-27; migration in progress, firmware not yet bench-verified) | 16 MHz AVR, **8 KB SRAM** (no dynamic allocation, small buffers), 5 V logic, 54 digital pins (15 PWM), 16 analog inputs (10-bit), 4 hardware UARTs, I2C on pins 20/21. Default `analogWrite` is 490/980 Hz: the 20 kHz motor PWM needs timer register setup. The Servo library takes Timer5 (pins 44-46 lose `analogWrite`). |
| **IMU** | BNO085 breakout | **BNO085 9-DOF** (I2C interface) | Planned on the Mega's I2C (SDA 20, SCL 21; address `0x4A`, ALT `0x4B`). UNVERIFIED: confirm the breakout is 5 V-tolerant on I2C (else level-shift) and that the BNO085 library fits in 8 KB SRAM (fallback: a small separate IMU board). Onboard Sensor Hub fusion outputs stable quaternions. |
| **LiDAR** | RPLiDAR (C1/M1/R2) | **RPLiDAR C1/M1/R2** (USB direct to RPi 5) | 2D 360° laser rangefinder. Appears as `/dev/ttyUSB*` (udev aliased to `/dev/rplidar`). |
| **Camera** | Chassis camera | **To Be Procured** (RPi Camera Module 3 Wide recommended) | Currently simulated or USB webcam stub. Procure 102° Wide FoV CSI-2 cam to prevent USB bus saturation. |
| **Motors** | 6× RMCS-5030 Planetary | 6× RMCS-5030 Planetary Geared DC | 12V, 60 RPM no-load, 40 kgf·cm rated, **39,524 CPR** quadrature encoder on output shaft. |
| **Motor Drivers** | 3× BTS7960 Dual H-Bridge | 3× BTS7960 (43A peak/channel) | 6 channels driven by Mega PWM (20 kHz target, needs timer setup). |
| **Arm Servos** | 5× MG996R Digital Servos | 5× MG996R (4-DOF serial arm + 3-finger gripper) | Driven by 50 Hz PWM from the Mega (Servo library). Separate 5V/6V buck converter rail. |
| **Drive Kinematics** | Rocker-Bogie 6WD | Rocker-Bogie 6-Wheel Skid-Steer | Skid-steer lateral scrub causes wheel odometry heading drift. **IMU is the SOLE heading authority**. Wheel encoders provide distance only. |

---

## 2. THE CARDINAL ANTI-HALLUCINATION RULES

### Rule A: Never Hallucinate Hardware or Runtimes
1. **RPi 5 has NO GPU**: Never write `device="cuda"`, `torch.cuda.is_available()`, or TensorRT pipelines. YOLOv8 must run with PyTorch CPU or ONNX Runtime CPU (`yolov8n.onnx` or `yolov8n_ncnn_model`).
2. **The Mega is NOT Linux**: Do not write POSIX threads, file I/O, or ROS 2 client libraries for it. It is a bare-metal 8-bit AVR with 8 KB SRAM: no dynamic allocation, no large buffers. (The retired ESP32 boards were bare-metal FreeRTOS/Arduino.)
3. **Mega pins are 5 V logic and drive only signal inputs** (BTS7960 inputs, servo signal lines, divider into an analog pin); never power a load from a pin. Do not feed 3.3 V-only parts without level shifting. (Retired ESP32 rule: GPIO34-39 were input-only.)
4. **Mega PWM**: `analogWrite()` exists but runs at 490/980 Hz; use timer registers for 20 kHz on the motor pins and keep motor PWM off pins 44-46 while the Servo library is used. (Retired ESP32 rule: use `ledcAttach`/`ledcWrite`.)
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
| `/camera/image_annotated/compressed` | `sensor_msgs/msg/CompressedImage` | `image_transport` `republish` (launch argument `compress_camera`, JPEG quality `camera_jpeg_quality`) | tuning GUI, remote viewers | Same as `/camera/image_annotated` | JPEG copy of `camera_node`'s annotated image (QR / sign / lane drawing) for Wi-Fi: the raw image is about 7 MB/s. Default on in `sensors.launch.py` (real rover), off in `simulation.launch.py`. Added 2026-12-06 (user OK) |
| `/pose` | `geometry_msgs/msg/PoseStamped`| `pose_estimator_node`| `local_planner_node`, `task_state_machine_node`| 50 Hz | Continuous fused rover pose in world/odom frame |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `local_planner_node` | `serial_bridge_node` | 10–20 Hz | Target linear ($v$) and angular ($\omega$) velocity |
| `/obstacle_list` | `igvc_msgs/msg/ObstacleList` | `lidar_obstacle_node`| `local_planner_node`, `dynamic_obstacle_node` | 10 Hz | Polar-to-Cartesian clustered 2D obstacle centroids |
| `/dynamic_obstacles`| `igvc_msgs/msg/ObstacleList` | `dynamic_obstacle_node`| `task_state_machine_node` | 10 Hz | Moving obstacles with non-zero tracked velocity |
| `/target_waypoint` | `geometry_msgs/msg/PoseStamped`| `task_state_machine` | `local_planner_node` | Event | Current target navigation goal in world frame |
| `/arm_cmd` | `igvc_msgs/msg/ArmCommand` | `task_state_machine` | `serial_bridge_node` | Event | 4× joint target angles (rad) + gripper state. The state machine sends the stow pose at start (at most 6 times, until `/arm_feedback` shows it) and the whole one-shot pick and place during PAYLOAD_GRASP (section 4.D) |
| `/arm_feedback` | `igvc_msgs/msg/ArmFeedback` | `serial_bridge_node` | `task_state_machine` (stage convergence, grip-current check, predicted arm mask), `camera_node` (arm mask) | 10 Hz | Measured joint angles, gripper state, grip current |
| `/qr_detection` | `igvc_msgs/msg/QRDetection` | `camera_node` | `checkpoint_correction_node` | Event | Decoded QR text, tag coordinates, checkpoint ID |
| `/checkpoint_correction` | `igvc_msgs/msg/CheckpointCorrection` | `checkpoint_correction_node` | `pose_estimator_node` | Event | Absolute ground-truth position reset $(x_{tag}, y_{tag})$ |
| `/slip_ratio` | `igvc_msgs/msg/SlipRatio` | `slip_detector_node` | `task_state_machine`, `checkpoint_correction_node` (blocks a reset while slipping) | 10 Hz | Metric $s = \frac{\|v_{enc} - v_{imu}\|}{v_{enc} + \epsilon}$ for terrain caution |
| `/lane_offset` | `geometry_msgs/msg/Vector3` | `lane_estimator_node` / `camera_node` | `local_planner_node` | 15–30 Hz | Lateral lane offset (`x`), heading error (`y`), confidence (`z` in `[0, 1]`) |
| `/lane_offset_v2` | `geometry_msgs/msg/Vector3` | `lane_estimator_node` | `local_planner_node` | 20 Hz | Colour-agnostic lane cue: `x` lateral offset (m, + = rover left of centre), `y` heading error (rad, + = pointing left of lane), `z` confidence `[0, 1]`. Planner default `lane_topic`; used as a soft goal shift only (LiDAR rollouts keep the veto) |
| `/lane_tape_points` | `sensor_msgs/msg/PointCloud2` | `lane_estimator_node` | `local_planner_node` | Per camera frame with a lane fit (conf >= 0.35) | Tape boundary points that agree with the fitted tape, `base_link` frame (x forward, y left, z 0), stamped with the image time. The planner keeps them in a world-frame tape map for the whole run (confirmed after `tape_confirm_hits` frames; a cell in the camera's clear view that stays unseen fades) and treats them as a wall the footprint may not cross, also behind and beside the rover. Added 2026-12-03 (user OK) |
| `/estop` | `std_msgs/msg/Bool` | safety / test harness | `simulated_esp32_bridge` / `serial_bridge_node` | Event | Software/hardware E-stop latch (`True` = latched brake, `False` = clear) |
| `/odometry/filtered_own` | `nav_msgs/msg/Odometry` | `pose_estimator_node` | downstream EKF / diagnostics | 50 Hz | Fused 2D pose + twist with covariances |
| `/speed_limit` | `std_msgs/msg/Float32` | `task_state_machine_node` | `local_planner_node` | Event | Active speed cap in m/s (`<= 0` means no limit) |
| `/target_heading` | `geometry_msgs/msg/Vector3` | `task_state_machine_node` (parking) / test harness | `local_planner_node` | Event, latched | Final heading wanted at a waypoint: `x`,`y` = the waypoint it applies to, `z` = yaw (rad, odom frame). The planner turns on the spot to it once inside the goal tolerance. Absent/other waypoints = no heading requirement |
| `/vo_speed` | `geometry_msgs/msg/Vector3Stamped` | `visual_odometry_node` / `sim_flow_sensor_node` (sim, opt-in `IGVC_SIM_FLOW=1`) / the downward optical-flow + ToF sensor (real rover; UART driver not written, needs the MTF-02P datasheet) | `pose_estimator_node` | Per camera frame / sensor sample | Ground speed in m/s: `x` forward, `y` lateral (+ = left), `z` quality in `[0, 1]` (0 = ignore sample). Used when `speed_source` is `fused` or `flow`; the default `speed_source` is still `encoders` |
| `/battery_voltage` | `std_msgs/msg/Float32` | `serial_bridge_node` (Mega frame `0x03`) / `simulated_esp32_bridge` | `pose_estimator_node` | 5 Hz | Battery voltage in V for the motor-model speed estimate (resistor divider into a Mega analog pin on the real rover). Subscribed only when `speed_source` is not `encoders` |
| `/payload_target` | `geometry_msgs/msg/PointStamped` | `camera_node` | `task_state_machine_node` | Per camera frame with the payload in view | Payload position in the `arm_base_link` frame (x forward, y left, z up), from the bottom edge of the colour blob (ground-plane ranging). Sim assumes a red 7 cm x 12 cm cylinder on a 0.33 m pedestal: see the `payload_*` camera_node parameters. The range error grows with depth squared (camera 0.07 m above the pedestal top: 0.25 m at 2.5 m, 0.02 m at 0.7 m), so `task_state_machine_node` keeps the samples in the odom frame weighted by that error (`grasp_plan.PayloadTrack`) |
| `/planner_pause` | `std_msgs/msg/Bool` | `task_state_machine_node` | `local_planner_node`, `camera_node` | Event, latched | `True` = the vision grasp drives `/cmd_vel`; the planner publishes nothing. `camera_node` runs the payload check ARMED (full resolution, gates, arm mask; a new lock is refused only while the PREDICTED arm mask touches the blob) while `True` and IDLE (coarse, 1 frame in 5, half scale, `payload_idle_min_area_px`, arm mask too) otherwise; `task_state_machine_node` halts early at a standoff when `/payload_target` is confirmed (`payload_trigger_*`, range <= `payload_trigger_range_m` 1.5 m) |
| `/cmd_vel_plant` | `geometry_msgs/msg/Twist` | `simulated_esp32_bridge` (only when `IGVC_SIM_PLANT_RELAY=1`) | ros_gz bridge to the Gazebo drive (replaces `/cmd_vel` in `simulation.launch.py`) | With `/cmd_vel` | Opt-in simulator motor plant: `/cmd_vel` with wheel speed scaled by `battery_voltage / nominal_voltage` and forward speed by `(1 - plant_slip)`. Off by default (the drive then follows `/cmd_vel`) |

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
   - Skid-steer side-slip term: `pose_estimator_node._advance` integrates the point `icr_x` m (default 0.04, from the Gazebo plant; the real rover needs a floor calibration) ahead of `base_link`, which has no sideways speed, so `base_link` is shifted by `-icr_x * (cos θ_k+1 - cos θ_k)` in x and `-icr_x * (sin θ_k+1 - sin θ_k)` in y. The heading is still the IMU yaw.
   - `speed_source:=flow` (no encoders): `flow_imu_fusion.FlowImuFusion`, a 1-D Kalman filter [v, accel bias] that predicts with the IMU forward acceleration (gravity removed with the IMU pitch), updates with `/vo_speed` (chi-square gate, health state) and with the motor model (`speed_fusion`) at low weight (`flow_model_sigma`); heading is still the IMU yaw. Default stays `encoders`.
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
5. If it makes <0.15 m of progress for 6 s it drives to a temporary **escape waypoint** (60–100° off the goal bearing, 3.5 s). Planned next: a rolling-grid A\* over the same memory for true dead ends. If the goal is more than 0.8 m away and the straight footprint corridor to it is blocked, it instead latches a **detour**: the goal bearing leans 1.3 rad to the freer side while something is ahead of the nose, until the corridor is clear or 14 s pass.
6. With `boundary_polygon` set (flat x0,y0,x1,y1,… in odom; empty = off) a rollout whose swept footprint comes within `boundary_margin_m` (0.10 m) of the polygon edge, or leaves it, is cut there like an obstacle hit (the stop rule still applies), and an escape waypoint whose 1.5 m leg is not inside by that margin is never used. Test it with `tools/validation/robust/s7_boundary.py` (ASSUMED 16 x 3 m rectangle; the rulebook layout is not known).
With the lane cue on (`/lane_offset_v2`), once nothing sits within 1.5 m in front of the nose each arc also pays `lane_score_w` x |lane offset of the arc end| + `lane_score_hw` x |end heading vs the lane| (`lane_end_cost`): the rover returns to the centre quickly after passing a cone, and is free to leave the lane while dodging.
Wheel odometry still gives distance only; the IMU is the sole heading authority (section B). Test it with `tools/validation/robust/s1_navigation.py`.

---

### D. One-shot payload pick and place and the holding area (ASSUMED, 2026-11-28)
The arm and gripper are always partly in the one fixed camera's view; software solves it (`igvc_perception/arm_view.py`: forward kinematics of the 4-DOF arm from `/arm_feedback`, camera mount pose, pinhole projection = predicted arm mask; `payload_visibility()` says visible / occluded / out_of_view).
1. The arm goes to the stow pose at start (`arm_stow_at_start`) with the gripper CLOSED: the arm is above the camera's field of view and the closed fingers stay out of it (open fingers swing outward into the view in simulation). The gripper opens only for the final reach (APPROACH stage) and is closed again at the reset pose.
2. PAYLOAD_GRASP (`task_state_machine_node`, pure parts in `igvc_planning/grasp_plan.py`): FIND (stand still, arm stowed, lock the payload) -> APPROACH (ONE continuous move: turn, then drive; the payload is tracked in the odom frame, so a gap in detections does not lose it; unseen payload predicted occluded/out_of_view = keep the tracked position, predicted visible but not detected for `payload_gone_s` = gone) -> SETTLE -> IK (`/solve_ik`, all poses at once) -> REACH: above-and-behind, pre-grasp, reach, close, lift, carry to the holding area, release, back up, fold, stow. No align loops, no reverse/creep retries.
3. Only a REAL failure stops it: grip current below `grip_min_current_a` after closing, a stalled arm (stage not converged in time), payload gone. (A camera lift check was tried and removed: a payload lifted only a few cm still ranges near its pedestal position, so it aborted good lifts.) Then the arm opens and stows, the log says `Payload NOT secured`, and the mission goes on. Payload never seen, or no IK service: the old fixed-pose sequence (LEGACY).
4. HOLDING AREA (ASSUMED, `grasp_plan.HOLDING_AREA`, parameters `holding_*`): payload centre at (x 0.03, y 0.16) m in `arm_base_link`, on the deck top (z 0), gripper pitch -1.4 rad (the pick uses -1.1: the held payload tilts 0.3 rad between pick and place; the closing fingers push it about 3 cm outward, so it rests near y 0.15-0.18 in simulation). It is beside the arm base on the left deck edge, NOT behind it: the waist is limited to +-1.57 rad, so every point behind the arm base (x < 0) needs |waist| > 90 deg and is unreachable. There is no holding area in the URDF and no retaining rim: confirm the place and add a rim on the real rover.
Held-payload torque (model of the URDF link masses): lift pose 0.88 N m (shoulder), hold poses at most 0.60 N m, stow with payload 0.77 N m, servo limit 1.10 N m. Test: `tools/validation/robust/s4b_vision_grasp.py` and `s12_grasp_driving.py` (payload on the holding area, arm at the reset pose).

## 5. ESP32 UART PROTOCOL (BYTE-ACCURATE)

Frame layout: `[0xAA] [MSG_ID] [LEN] [PAYLOAD...] [CHECKSUM]`
- `START_BYTE` = `0xAA` (1 byte)
- `MSG_ID` = 1 byte (`0x01`: EncoderState, `0x02`: ArmFeedback, `0x10`: CmdVel, `0x11`: ArmCmd, `0x12`: SoftEstop, `0x20`: IMUData)
- `LEN` = Payload length in bytes (1 byte)
- `PAYLOAD` = `LEN` bytes (little-endian binary representation)
- `CHECKSUM` = 1 byte: XOR of `MSG_ID ^ LEN ^ PAYLOAD[0] ^ ... ^ PAYLOAD[LEN-1]`

- Mega frame `0x03` (Mega to Pi, battery voltage): `LEN` = 4, payload one little-endian `float32` (`<f`) in V, sent by the Mega at about 5 Hz from the divider on `PIN_BATTERY_ADC` (A1, divider ratio 4.0); `serial_bridge_node` publishes it on `/battery_voltage`.

- `0x12` SoftEstop (Pi -> Mega): `LEN` = 1, payload `1` = latch software E-stop, `0` = clear. `serial_bridge_node` sends it on every `/estop` change and re-sends it at 2 Hz once `/estop` has been seen. The Mega latches on a `1` or on an open hardware E-stop circuit (pin 30, normally-closed switch to GND), freezes the arm and zeroes the motors, and clears only on a `0` frame while the pin reads healthy.
- `0x20` IMUData is NOT sent while the BNO085 has reported nothing for more than 100 ms.

### Heartbeat & Failsafe:
The low-level firmware (Mega; previously the ESP32 motor board) **MUST** implement a 500ms watchdog on `0x10` (`/cmd_vel`). If no valid motion packet is received within 500ms, the ESP32 automatically sets all 6 motor PWM outputs to 0 (neutral brake).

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
