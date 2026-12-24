# AGENTS.md — IGVC Autonomous Rover Ground Truth & Guardrails
> **CRITICAL DIRECTIVE**: You are working on the GUJCOST Robofest 6.0 IGVC Rover project.
> Every agent, LLM, or pair-programmer operating in this repository MUST strictly abide by the rules, hardware constraints, data contracts, and verification protocols in this file.
> Zero hallucination is tolerated. Do not invent hardware, do not assume GPU availability, do not mix ROS 1 and ROS 2, and do not make up APIs.

---

## 1. HARDWARE REALITY MANIFEST (FROZEN)

| Subsystem | Specified in Original Report | **Actual Physical Hardware Present** | Critical Constraints & Implications |
| :--- | :--- | :--- | :--- |
| **Compute** | Jetson Orin Nano 8GB | **Raspberry Pi 5 (16GB RAM, aarch64)** | **NO CUDA / NO NVIDIA GPU**. All inference (YOLOv8-nano, OpenCV) runs on 4-core Cortex-A76 CPU or optional NPU (Hailo-8L). Never write CUDA/TensorRT code. Powered by its OWN 4-cell battery shield on the Pi (owner-tested; model not recorded), separate from the motor battery; only USB links the Pi to the Mega, LiDAR and cameras. The motor battery is a 4S2P LiFePO4 pack, 12.8 V nominal (14.6 V full), 12 Ah, 3C (36 A). |
| **OS & Middleware** | Ubuntu 22.04 / Humble | **Ubuntu 24.04.5 LTS (Noble Numbat) / ROS 2 Jazzy Jalisco** | Python 3.12 default (NO `distutils`). ROS 2 Jazzy packages only (`ros-jazzy-*`). Use `ament_python` and `ament_cmake`. |
| **Microcontroller (Low-level)** | STM32G474RE | **One Arduino Mega 2560** (ATmega2560, USB-Serial) replacing the ESP32 boards (decision 2026-11-27; firmware compiles and its byte protocol is tested against the Pi bridge, but it is NOT bench-verified on a wired board: `firmware/mega_controller/README.md`) | 16 MHz AVR, **8 KB SRAM** (no dynamic allocation, small buffers), 5 V logic, 54 digital pins (15 PWM), 16 analog inputs (10-bit), 4 hardware UARTs, I2C on pins 20/21. Default `analogWrite` is 490/980 Hz: the 20 kHz motor PWM needs timer register setup. The Servo library takes Timer5 (pins 44-46 lose `analogWrite`). |
| **IMU** | BNO085 breakout | **BNO085 9-DOF** (I2C interface) | **Wired to the Raspberry Pi 5 I2C bus 1** (pin 3 SDA, pin 5 SCL, 3.3 V, address `0x4A`; owner 2026-12-15), NOT to the Mega. Launch default `imu_source:=bno08x_driver` publishes `/imu/data` with the SH2 GAME rotation vector (no magnetometer; parameter `game_rotation_vector`). The Mega firmware has `IMU_ENABLE 0`: it does not touch the sensor and sends no `0x20` frame (one `/imu/data` publisher). NOT bench-verified on the rover. Onboard Sensor Hub fusion outputs stable quaternions. |
| **LiDAR** | RPLiDAR (C1/M1/R2) | **RPLiDAR C1/M1/R2** (USB direct to RPi 5) | 2D laser rangefinder, mounted field of view 230° (`robot_geometry.yaml` `lidar_fov_deg`); the obstacle clusters use 200° (`rover_params.yaml` `scan_fov_deg`, owner 2026-12-24). Appears as `/dev/ttyUSB*` (udev aliases `/dev/rplidar` and `/dev/ttyRPLIDAR`). Side ToF distance sensors on all 4 sides are PLANNED by the owner, NOT bought or wired, and have no topic yet (a new topic needs the owner's OK). |
| **Camera** | Chassis camera | **Two USB webcams** (owner 2026-12-07; the FINGERS 722 720p is in the 2026-12-01 quotation, `docs/INVENTORY_FINAL.md`; field of view NOT published: measure it with `tools/calibration/camera_intrinsics.py`). One job per camera: the **top** camera = signs, traffic light, QR only; the **bottom** camera (front, ASSUMED 0.30 m high, 35 deg down, launch arg `down_camera`, default false) = NOT used for lanes now (owner 2026-12-24: lane code is off by default, `lane_enabled` false); it feeds zone-edge detection only when fitted and `zone_detect` / `axis_fixes` need it. The RPi Camera Module 3 Wide (102° CSI-2) is only a recommendation and is not bought. | Simulator: top camera 640x360 px, HFOV 1.229 rad (ASSUMED); bottom camera 640x360, HFOV 1.4 rad (ASSUMED; `robot_geometry.yaml` `camera_down_*`). Real rover: `v4l2_camera` for both (`top_camera_usb`, `down_camera` launch args, udev aliases `/dev/video_top`, `/dev/video_down`; NOT run on hardware) or `camera_ros` for a CSI top camera (`enable_camera_driver`). Two USB cameras load the Pi USB bus: use 640x360 MJPEG. |
| **Motors** | 6× RMCS-5030 Planetary | **6× Rhino IG32 12 V planetary geared DC** (2026-12-01 quotation, `docs/INVENTORY_FINAL.md`) | 12V, 60 RPM no-load, 40 kgf·cm rated, 7.5 A max load (stall current not stated). **NO ENCODER on the real rover**: the drive is open loop (duty = wheel speed / 0.74 m/s, firmware `V_FULL_DUTY_M_S`). The RMCS-5030 and its 39,524 CPR encoder are NOT fitted (the simulator still has an `encoder_cpr` parameter; it is unused). |
| **Motor Drivers** | 3× BTS7960 Dual H-Bridge | **2× Rhino MD20Amp single-channel drivers, ONE PER SIDE** (owner 2026-12-17; replaces the 6 BTS7960 of 2026-12-08, now spare). The 3 motors of a side are wired in parallel on that driver. The 6 inline 10 A fuses stay, one per motor lead | Sign-magnitude: **PWM + DIR** per side: left PWM pin 5 (OC3A), DIR pin 2; right PWM pin 6 (OC4A), DIR pin 7 (Timer3/Timer4, 20 kHz = the driver maximum). PWM low = brake. 20 A continuous per driver, but 3 motors at 7.5 A max load = 22.5 A per side. The on-board limiter CHOPS the current at the DIP-set peak (60/40/16 A); it does NOT latch off. No reverse-polarity protection. The drivers make their own 5 V: no logic buck needed. Hardware E-stop through the SLP pin is UNVERIFIED (the exact MD20Amp manual was not found; facts from Robokits RMCS-2313 and Cytron MD20A): `docs/bringup/WIRING_CARD.md`. |
| **Arm Servos** | 5× MG996R Digital Servos | **5× RKI-1248 servos** (6-8.4 V, 1.52 N·m stall at 6 V). The real arm is **3-DOF (waist, shoulder, elbow) + 1-DOF gripper**, no wrist (`ARM_HAS_WRIST 0` in `config.h`); the simulator model is still 4-DOF. **The PoC runs WITHOUT the arm** (`arm_enabled` default `false`; the code is kept). | 50 Hz PWM from the Mega (Servo library, Timer5). Separate 6-7.4 V buck rail (never the Pi rail). Link lengths of the real arm are pending (ASSUMED in the sim). |
| **Drive Kinematics** | Rocker-Bogie 6WD | Rocker-Bogie 6-Wheel Skid-Steer | Skid-steer lateral scrub causes wheel odometry heading drift. **IMU is the SOLE heading authority**. There are NO wheel encoders: distance/speed comes from the MTF-02P optical-flow + ToF sensor fused with the IMU (`speed_source:=flow`), with a motor model at low weight. |

---

## 2. THE CARDINAL ANTI-HALLUCINATION RULES

### Rule A: Never Hallucinate Hardware or Runtimes
1. **RPi 5 has NO GPU**: Never write `device="cuda"`, `torch.cuda.is_available()`, or TensorRT pipelines. YOLOv8 must run with PyTorch CPU or ONNX Runtime CPU (`yolov8n.onnx` or `yolov8n_ncnn_model`).
2. **The Mega is NOT Linux**: Do not write POSIX threads, file I/O, or ROS 2 client libraries for it. It is a bare-metal 8-bit AVR with 8 KB SRAM: no dynamic allocation, no large buffers. (The retired ESP32 boards were bare-metal FreeRTOS/Arduino.)
3. **Mega pins are 5 V logic and drive only signal inputs** (MD20Amp PWM/DIR inputs, servo signal lines, divider into an analog pin); never power a load from a pin. Do not feed 3.3 V-only parts without level shifting. (Retired ESP32 rule: GPIO34-39 were input-only.)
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
| `/encoder_state` | `igvc_msgs/msg/EncoderState` | `serial_bridge_node` (real rover) / `simulated_mega_bridge` (sim) | `dashboard_node` only. `pose_estimator_node` does NOT subscribe | 50 Hz | Seq counter and E-stop state. The motor tick fields are always 0: the rover has NO wheel encoders (Mega frame `0x01`) |
| `/imu/data` | `sensor_msgs/msg/Imu` | `bno08x_driver` on the Pi I2C (default `imu_source:=bno08x_driver`, rotation vector with magnetometer; `game_rotation_vector:=true` drops the magnetometer); alternatives `bno085_i2c_node` (`i2c`) or `serial_bridge_node` (`serial`, only with Mega firmware `IMU_ENABLE 1`). Exactly one publisher at a time | `pose_estimator_node`, `slip_detector_node` | 100 Hz | Direct BNO085 orientation quaternion & angular vel |
| `/scan` | `sensor_msgs/msg/LaserScan` | `rplidar_node` | `lidar_obstacle_node` | 10 Hz | 2D laser range scan, 230° view on the real rover |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | top camera driver (`camera_ros` CSI or `v4l2_camera` USB, real rover) / the Gazebo bridge (sim) | `camera_node` | 15–30 Hz | Raw RGB frames of the TOP camera for QR, traffic sign and traffic light detection (with `down_camera` true, `camera_node` runs no lane code: `lane_enabled` false) |
| `/camera_down/image_raw` | `sensor_msgs/msg/Image` | bottom camera driver (`v4l2_camera`, real rover, launch arg `down_camera`, default false until fitted) / the Gazebo bridge (sim, default on) | `lane_estimator_node` (only with `lane_enabled` true, default false; simulator: always), `zone_edge_node` (`zone_detect` / `axis_fixes`) | 15 Hz | Raw frames of the BOTTOM camera, for lane/tape and zone-edge detection only. Added 2026-12-07 (user OK) |
| `/camera_down/image_raw/compressed` | `sensor_msgs/msg/CompressedImage` | `image_transport` `republish` (with `compress_camera`) | tuning GUI "Down camera" tab, remote viewers | Same as `/camera_down/image_raw` | JPEG copy of the bottom camera for Wi-Fi. Added 2026-12-07 (user OK) |
| `/camera/image_annotated/compressed` | `sensor_msgs/msg/CompressedImage` | `image_transport` `republish` (launch argument `compress_camera`, JPEG quality `camera_jpeg_quality`) | tuning GUI, remote viewers | Same as `/camera/image_annotated` | JPEG copy of `camera_node`'s annotated image (QR / sign / lane drawing) for Wi-Fi: the raw image is about 7 MB/s. Default on in `sensors.launch.py` (real rover), off in `simulation.launch.py`. Added 2026-12-06 (user OK) |
| `/pose` | `geometry_msgs/msg/PoseStamped`| `pose_estimator_node`| `local_planner_node`, `task_state_machine_node`| 50 Hz | Continuous fused rover pose in world/odom frame |
| `/ultrasonic/fl`, `/ultrasonic/fr`, `/ultrasonic/rl`, `/ultrasonic/rr`, `/ultrasonic/rear` | `sensor_msgs/msg/Range` | `serial_bridge_node` (Mega frame `0x05`) / `simulated_mega_bridge` (sim) | `local_planner_node` (`ultrasonic_topics`), `live_view_node` | One sensor every 33 ms | Five short-range top-plate sensors. The planner keeps their points for `ultrasonic_mem_s` (2 s) |
| `/map` | `nav_msgs/msg/OccupancyGrid` | `occupancy_grid_mapping_node` (`igvc_localization`, started by `rover_bringup.launch.py`) | `dashboard_node`, tuning GUI | 2 Hz (`publish_rate`) | Occupancy grid built from the LiDAR during the run |
| `/homing_path` | `nav_msgs/msg/Path` | `occupancy_grid_mapping_node` (only when the rover is more than 0.5 m from the origin) | `dashboard_node`, tuning GUI | With `/map` | A* path back to the origin over the occupancy grid. Shown in the GUI; the drive does not follow it |
| `/arm/status` | `std_msgs/msg/String` | `arm_manipulator_node` (arm only, `arm_enabled` true) | `task_state_machine_node` | Event | Arm status text used by the payload stage |
| `/arm/target_pose` | `geometry_msgs/msg/Point` | test harness `tools/validation/robust/s4_grasp.py` (arm only) | `arm_manipulator_node` | Event | Arm target point. Arm off for the PoC |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | `local_planner_node` | `serial_bridge_node` | 10–20 Hz | Target linear ($v$) and angular ($\omega$) velocity |
| `/obstacle_list` | `igvc_msgs/msg/ObstacleList` | `lidar_obstacle_node`| `local_planner_node`, `dynamic_obstacle_node` | 10 Hz | Polar-to-Cartesian clustered 2D obstacle centroids |
| `/dynamic_obstacles`| `igvc_msgs/msg/ObstacleList` | `dynamic_obstacle_node`| `local_planner_node` (`task_state_machine_node` only with `enable_dynamic_stop`, default false) | 10 Hz | Mover candidates (strict tracker `igvc_perception/mover_tracker.py`). Launch arg `movers_enabled`: rover default TRUE since 2026-12-23 (owner: movers can appear anywhere); `false` = PoC (the simulator launch default), the node is not started and every object is a static obstacle. The planner applies the mover definition (`mover_definition.py`), the planned-path geometry (`mover_relevance.py`) and, optionally, route waypoints tagged "Dynamic zone" (`mover_zone.py`) |
| `/target_waypoint` | `geometry_msgs/msg/PoseStamped`| `task_state_machine` | `local_planner_node` | Event | Current target navigation goal in world frame |
| `/arm_cmd` | `igvc_msgs/msg/ArmCommand` | `task_state_machine` | `serial_bridge_node` | Event | 4× joint target angles (rad) + gripper state. The state machine sends the stow pose at start (at most 6 times, until `/arm_feedback` shows it) and the whole one-shot pick and place during PAYLOAD_GRASP (section 4.D) |
| `/arm_feedback` | `igvc_msgs/msg/ArmFeedback` | `serial_bridge_node` | `task_state_machine` (stage convergence, grip-current check, predicted arm mask), `camera_node` (arm mask) | 10 Hz | Measured joint angles, gripper state, grip current |
| `/qr_detection` | `igvc_msgs/msg/QRDetection` | `camera_node` | `task_state_machine_node` (decision zone, `decision_zone.py`: QR over AprilTag (`tag_detect.py`, cv2.aruco 36h11) over the sign; the route choice is LEFT / RIGHT / STRAIGHT, parser `igvc_planning/qr_route.py`). **QR codes do NOT correct the pose** (removed 2026-12-03); `checkpoint_correction_node` does not subscribe | Event | Decoded QR text, tag coordinates, checkpoint ID |
| `/checkpoint_correction` | `igvc_msgs/msg/CheckpointCorrection` | `checkpoint_correction_node` (id 200) and `pose_fix_node` (ids 210-214, launch arg `axis_fixes`, default true; second publisher, owner OK 2026-12-15) | `pose_estimator_node` | Event | Absolute position fix $(x, y)$ from a **LiDAR landmark match** (`scan_match.py`, `checkpoint_id` 200); heading is not touched. The landmark map `landmark_map.yaml` is the ASSUMED simulator layout. No QR input |
| `/slip_ratio` | `igvc_msgs/msg/SlipRatio` | `slip_detector_node` | `task_state_machine`, `checkpoint_correction_node` (blocks a reset while slipping) | 10 Hz | Metric $s = \frac{\|v_{wheel} - v_{ground}\|}{\|v_{wheel}\| + \epsilon}$ for terrain caution: $v_{wheel}$ = motor model (no encoders), $v_{ground}$ = `/vo_speed` (quality gated) |
| `/lane_offset` | `geometry_msgs/msg/Vector3` | `camera_node` | none by default (`local_planner_node` reads `lane_topic`, whose default is `/lane_offset_v2`) | 15–30 Hz | Lateral lane offset (`x`), heading error (`y`), confidence (`z` in `[0, 1]`) |
| `/lane_offset_v2` | `geometry_msgs/msg/Vector3` | `lane_estimator_node` (only with `lane_enabled` true, default false; reads the bottom camera when `down_camera` true, else the top camera) | `local_planner_node` | 20 Hz | Colour-agnostic lane cue: `x` lateral offset (m, + = rover left of centre), `y` heading error (rad, + = pointing left of lane), `z` confidence `[0, 1]`. Planner default `lane_topic`; used as a soft goal shift only (LiDAR rollouts keep the veto) |
| `/zone_edge` | `geometry_msgs/msg/PointStamped` | `zone_edge_node` (launch arg `zone_detect`, default false, or `axis_fixes`, default true; bottom camera, must be FITTED) | `task_state_machine_node`, `pose_fix_node` | Event, only while `/zone_edge_arm` is true; with `axis_fixes` (`always_armed`) the whole mission and `/zone_edge_arm` is ignored | Entry edge of the NAV STOP / PARK box seen on the floor ahead, `base_link` frame (`x` = ground distance ahead, `y` 0). The state machine moves that waypoint to edge + box depth / 2 along the heading (at most `zone_max_shift_m` from the route point); never a lane or a wall, never blocks motion. Added 2026-12-15 (user OK); `always_armed` added 2026-12-15 (owner OK) |
| `/zone_edge_arm` | `std_msgs/msg/Bool` | `task_state_machine_node` (only with `zone_detect`) | `zone_edge_node` | 10 Hz while `zone_detect` | `True` within `zone_arm_range_m` (3 m) of a `Nav Stop` / `Parking Bay` waypoint not yet corrected by an edge. Service `/zone_edge_node/learn_colour` (`std_srvs/Trigger`) learns the marker colour from the current frame. Added 2026-12-15 (user OK) |
| `/lane_tape_points` | `sensor_msgs/msg/PointCloud2` | `lane_estimator_node` | `local_planner_node` | Per camera frame with a lane fit (conf >= 0.35) | Tape boundary points that agree with the fitted tape, `base_link` frame (x forward, y left, z 0), stamped with the image time. The planner keeps them in a world-frame tape map for the whole run (confirmed after `tape_confirm_hits` frames; a cell in the camera's clear view that stays unseen fades) and treats them as a wall the footprint may not cross, also behind and beside the rover. Added 2026-12-03 (user OK) |
| `/estop` | `std_msgs/msg/Bool` | safety / test harness / tuning GUI; `serial_bridge_node` (real rover: `True` when the Mega reports its hardware latch in frame `0x01`, repeated every 0.5 s while latched; added 2026-12-08, user OK) | `simulated_mega_bridge` / `serial_bridge_node` / `pose_estimator_node` / `local_planner_node` (zero `/cmd_vel`, no planning) / `task_state_machine_node` (pause, timers shifted on clear) | Event | Software/hardware E-stop latch (`True` = latched brake, `False` = clear). Latched if EITHER source is latched: a software `False` never lifts a hardware latch. To clear: release the switch, then publish `False` |
| `/odometry/filtered_own` | `nav_msgs/msg/Odometry` | `pose_estimator_node` | downstream EKF / diagnostics | 50 Hz | Fused 2D pose + twist with covariances |
| `/speed_limit` | `std_msgs/msg/Float32` | `task_state_machine_node` | `local_planner_node` | Event | Active speed cap in m/s (`<= 0` means no limit) |
| `/target_heading` | `geometry_msgs/msg/Vector3` | `task_state_machine_node` (parking) / test harness | `local_planner_node` | Event, latched | Final heading wanted at a waypoint: `x`,`y` = the waypoint it applies to, `z` = yaw (rad, odom frame). The planner turns on the spot to it once inside the goal tolerance. Absent/other waypoints = no heading requirement |
| `/vo_speed` | `geometry_msgs/msg/Vector3Stamped` | `visual_odometry_node` / `sim_flow_sensor_node` (sim, default ON; `sim_flow:=false` or `IGVC_SIM_FLOW=0` turns it off) / the MicoAir MTF-02P optical-flow + ToF sensor on the Pi 5 UART (real rover, owner 2026-12-15: `serial_bridge_node` reads `/dev/ttyAMA0` itself, MicoLink or MSPv2 auto-detected, parameters `flow_port` and `enable_flow_vo`, both set in `rover_params.yaml` (`enable_flow_vo` true); the Mega MICOLINK parser is off and frame `0x04` is ignored while `flow_port` is set. Axis map, signs and baud are UNVERIFIED bench items; the parser and the port ran on the Pi) | `pose_estimator_node`, `slip_detector_node` | Per camera frame / sensor sample | Ground speed in m/s: `x` forward, `y` lateral (+ = left), `z` quality in `[0, 1]` (0 = ignore sample). Used when `speed_source` is `fused` or `flow`; the launch default and node default is `flow` (`encoders` is not supported: the node raises an error) |
| `/battery_voltage` | `std_msgs/msg/Float32` | `serial_bridge_node` (Mega frame `0x03`) / `simulated_mega_bridge` | `pose_estimator_node` (only when `use_battery_voltage` is true: node default true, `rover_bringup.launch.py` passes `false`), `slip_detector_node` | 5 Hz | Battery voltage in V for the motor-model speed estimate (resistor divider into a Mega analog pin on the real rover; the ratio 4.0 is a placeholder until measured) |
| `/payload_target` | `geometry_msgs/msg/PointStamped` | `camera_node` | `task_state_machine_node` | Per camera frame with the payload in view | Payload position in the `arm_base_link` frame (x forward, y left, z up), from the bottom edge of the colour blob (ground-plane ranging). Sim assumes a red 7 cm x 12 cm cylinder on a 0.33 m pedestal: see the `payload_*` camera_node parameters. The range error grows with depth squared (camera 0.07 m above the pedestal top: 0.25 m at 2.5 m, 0.02 m at 0.7 m), so `task_state_machine_node` keeps the samples in the odom frame weighted by that error (`grasp_plan.PayloadTrack`) |
| `/planner_pause` | `std_msgs/msg/Bool` | `task_state_machine_node` | `local_planner_node`, `camera_node` | Event, latched | `True` = the vision grasp drives `/cmd_vel`; the planner publishes nothing. `camera_node` runs the payload check ARMED (full resolution, gates, arm mask; a new lock is refused only while the PREDICTED arm mask touches the blob) while `True` and IDLE (coarse, 1 frame in 5, half scale, `payload_idle_min_area_px`, arm mask too) otherwise; `task_state_machine_node` halts early at a standoff when `/payload_target` is confirmed (`payload_trigger_*`, range <= `payload_trigger_range_m` 1.5 m) |
| `/cmd_vel_plant` | `geometry_msgs/msg/Twist` | `simulated_mega_bridge` (only when `IGVC_SIM_PLANT_RELAY=1`) | ros_gz bridge to the Gazebo drive (replaces `/cmd_vel` in `simulation.launch.py`) | With `/cmd_vel` | Opt-in simulator motor plant: `/cmd_vel` with wheel speed scaled by `battery_voltage / nominal_voltage` and forward speed by `(1 - plant_slip)`. Off by default (the drive then follows `/cmd_vel`) |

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
   - The real rover has NO wheel encoders. The speed $v$ above is a model value; the real $v$ comes from `speed_source` (`flow` or `fused`; there is no `encoders` mode in the code). The 50 Hz loop never reads `/encoder_state`.
   - `speed_source:=flow` (launch default and node default): `flow_imu_fusion.FlowImuFusion`, a 1-D Kalman filter [v, accel bias] that predicts with the IMU forward acceleration (gravity removed with the IMU pitch), updates with `/vo_speed` (chi-square gate, health state) and with the motor model (`speed_fusion`) at low weight (`flow_model_sigma`); heading is still the IMU yaw. `speed_source:=fused` = motor model corrected by `/vo_speed` (camera VO or flow) and an IMU stand-still check. Until `/vo_speed` is published (`enable_flow_vo` default false on the real rover), `flow` runs on the motor model + IMU only.
2. **Event-Triggered LiDAR Landmark Fix** (a QR code is NOT a pose reset: QR codes only select the route, LEFT / RIGHT / STRAIGHT, in `task_state_machine_node`):
   When `checkpoint_correction_node` matches the LiDAR scan to a static landmark (`scan_match.py`), it publishes `/checkpoint_correction` and the estimator sets
   $$x \leftarrow x_{\text{landmark}}, \quad y \leftarrow y_{\text{landmark}}$$
   A fix is blocked while `/slip_ratio` reports slipping. Heading $\theta$ is **NOT** reset: it stays the stable fused IMU yaw. The landmark map is the ASSUMED simulator layout; the real arena needs its own.

### C. Local Motion Planning (rollout planner — replaced APF on 2026-11-26)
The local planner (`local_planner_node`) is a **sample-and-score rollout planner** (Dynamic-Window / Nav2-DWB family). APF is retired: it traps in local minima, oscillates between obstacles and ignores footprint and speed limits.
Every cycle (10 Hz) it:
1. Keeps LiDAR obstacles in a **world-frame memory** (`obstacle_memory_s` default 1e9 = the whole run; an entry is dropped only when the LiDAR can see that spot and reports nothing, or on a pose jump). The mounted LiDAR has a partial 230° field of view (`lidar_fov_deg`), so obstacles beside the body must not be forgotten.
2. Rolls out constant-$(v,\omega)$ arcs over a 3 s horizon ($v \le 0.6$ m/s, $|\omega| \le 1.4$ rad/s).
3. Rejects arcs whose swept **0.98 × 0.71 m footprint** comes within the 0.07 m safety margin of an obstacle, or that cannot stop ($a = 1.2$ m/s², the `max_decel` parameter; default declared in `local_planner_node.py`, not overridden in `rover_params.yaml`) before the contact point.
4. Chooses the arc with the best score: goal progress + end-heading error + clearance + speed − steering change; a truncated arc is penalised.
5. If it makes <0.15 m of progress for 6 s it drives to a temporary **escape waypoint** (60–100° off the goal bearing, 3.5 s). Planned next: a rolling-grid A\* over the same memory for true dead ends. If the goal is more than 0.8 m away and the straight footprint corridor to it is blocked, it instead latches a **detour**: the goal bearing leans 1.3 rad to the freer side while something is ahead of the nose, until the corridor is clear or 14 s pass.
6. With `boundary_polygon` set (flat x0,y0,x1,y1,… in odom; empty = off) a rollout whose swept footprint comes within `boundary_margin_m` (0.10 m) of the polygon edge, or leaves it, is cut there like an obstacle hit (the stop rule still applies), and an escape waypoint whose 1.5 m leg is not inside by that margin is never used. Test it with `tools/validation/robust/s7_boundary.py` (ASSUMED 16 x 3 m rectangle; the rulebook layout is not known).
With the lane cue on (`/lane_offset_v2`), once nothing sits within 1.5 m in front of the nose each arc also pays `lane_score_w` x |lane offset of the arc end| + `lane_score_hw` x |end heading vs the lane| (`lane_end_cost`): the rover returns to the centre quickly after passing a cone, and is free to leave the lane while dodging.
Scan watchdog (2026-12-15): a scan that the tilt gate ignores (ramp, `scan_tilt_gate_deg`) still counts as ALIVE (`soft_map.scan_alive`), so the rover keeps driving on the ramp with the LiDAR ignored and the ultrasonics still active; only a missing `/scan` (no scan at all for `scan_timeout_s`) holds the rover still.
Route waypoint in an obstacle (2026-12-15, `waypoint_clear.py`, `task_state_machine_node`, params `wp_clear_*`, `wp_slide_max_m`): ONLY when the rover is stuck (distance to the CURRENT waypoint shrank by less than `wp_stuck_m` 0.15 m for `wp_stuck_s` 5 s; waypoints ahead are never touched) and the current waypoint within `wp_clear_range_m` lies inside `wp_clear_m` (0.45 m) + radius of a live `/obstacle_list` cluster, it slides along the route to the nearest free point (at most `wp_slide_max_m`), or a plain via point is skipped; NAV STOP, dwell, PARK, payload, decision-zone and entry targets and the last waypoint are NEVER moved (hold + log). Only LiDAR clusters count (ultrasonic hits have no topic).
Wheel odometry still gives distance only; the IMU is the sole heading authority (section B). Test it with `tools/validation/robust/s1_navigation.py`.

---

### D. One-shot payload pick and place and the holding area (ASSUMED, 2026-11-28)
The PoC runs WITHOUT the arm: `arm_enabled` defaults to `false` in `rover_bringup.launch.py` and `simulation.launch.py` (no arm nodes, no payload stage). This section applies only with `arm_enabled:=true`. The real arm is 3-DOF + gripper with RKI-1248 servos. The code (`arm_dof` 3 in `robot_geometry.yaml`, `arm_ik_solver_node`, `arm_manipulator_node`, `grasp_plan.py`) drives the arm as 3-DOF with the wrist held at `arm_wrist_fixed` (-1.047 rad); the simulator URDF still has the wrist joint (`arm_joint_4`), and the 4-DOF closed-form IK is kept for `arm_dof:=4`. The link lengths are ASSUMED (0.15 / 0.14 / 0.08 m).
The arm and gripper are always partly in the one fixed camera's view; software solves it (`igvc_perception/arm_view.py`: forward kinematics of the arm from `/arm_feedback`, camera mount pose, pinhole projection = predicted arm mask; `payload_visibility()` says visible / occluded / out_of_view).
1. The arm goes to the stow pose at start (`arm_stow_at_start`) with the gripper CLOSED: the arm is above the camera's field of view and the closed fingers stay out of it (open fingers swing outward into the view in simulation). The gripper opens only for the final reach (APPROACH stage) and is closed again at the reset pose.
2. PAYLOAD_GRASP (`task_state_machine_node`, pure parts in `igvc_planning/grasp_plan.py`): FIND (stand still, arm stowed, lock the payload) -> APPROACH (ONE continuous move: turn, then drive; the payload is tracked in the odom frame, so a gap in detections does not lose it; unseen payload predicted occluded/out_of_view = keep the tracked position, predicted visible but not detected for `payload_gone_s` = gone) -> SETTLE -> IK (`/solve_ik`, all poses at once) -> REACH: above-and-behind, pre-grasp, reach, close, lift, carry to the holding area, release, back up, fold, stow. No align loops, no reverse/creep retries.
3. Only a REAL failure stops it: grip current below `grip_min_current_a` after closing, a stalled arm (stage not converged in time), payload gone. (A camera lift check was tried and removed: a payload lifted only a few cm still ranges near its pedestal position, so it aborted good lifts.) Then the arm opens and stows, the log says `Payload NOT secured`, and the mission goes on. Payload never seen, or no IK service: the old fixed-pose sequence (LEGACY).
4. HOLDING AREA (ASSUMED, `grasp_plan.HOLDING_AREA`, parameters `holding_*`, values in `robot_geometry.yaml`): payload centre at (x 0.02, y 0.19) m in `arm_base_link`, on the deck top (z 0), gripper pitch -1.4 rad (the pick uses -1.1: the held payload tilts 0.3 rad between pick and place; the closing fingers push it about 3 cm outward, so it rested near y 0.15-0.18 in simulation with the earlier 4-DOF arm and holding point (x 0.03, y 0.16): NOT re-measured for the 3-DOF arm). It is beside the arm base on the left deck edge, NOT behind it: the waist is limited to +-1.57 rad, so every point behind the arm base (x < 0) needs |waist| > 90 deg and is unreachable. There is no holding area in the URDF and no retaining rim: confirm the place and add a rim on the real rover.
Held-payload torque (model of the URDF link masses; computed with the earlier 4-DOF arm and the MG996R-era limit, NOT re-run for the 3-DOF arm): lift pose 0.88 N m (shoulder), hold poses at most 0.60 N m, stow with payload 0.77 N m. The servo limit in the code is now `servo_effort_nm` 1.52 N m (RKI-1248 at 6 V; the 1.10 N m of the first model was the MG996R). Test: `tools/validation/robust/s4b_vision_grasp.py` and `s12_grasp_driving.py` (payload on the holding area, arm at the reset pose).

## 5. MEGA UART PROTOCOL (BYTE-ACCURATE, Pi <-> Arduino Mega 2560)

Frame layout: `[0xAA] [MSG_ID] [LEN] [PAYLOAD...] [CHECKSUM]`
- `START_BYTE` = `0xAA` (1 byte)
- `MSG_ID` = 1 byte (`0x01`: EncoderState, `0x02`: ArmFeedback, `0x03`: Battery, `0x04`: Flow, `0x05`: Ultrasonic, `0x10`: CmdVel, `0x11`: ArmCmd, `0x12`: SoftEstop, `0x20`: IMUData)
- `LEN` = Payload length in bytes (1 byte)
- `PAYLOAD` = `LEN` bytes (little-endian binary representation)
- `CHECKSUM` = 1 byte: XOR of `MSG_ID ^ LEN ^ PAYLOAD[0] ^ ... ^ PAYLOAD[LEN-1]`

- Mega frame `0x03` (Mega to Pi, battery voltage): `LEN` = 4, payload one little-endian `float32` (`<f`) in V, sent by the Mega at about 5 Hz from the divider on `PIN_BATTERY_ADC` (A1, divider ratio 4.0); `serial_bridge_node` publishes it on `/battery_voltage`.
- Mega frame `0x05` (Mega to Pi, ultrasonic: 5 top-plate sensors FL, FR, RL, RR, REAR, one sensor every 33 ms) is published by `serial_bridge_node` as `/ultrasonic/<name>` (`sensor_msgs/msg/Range`, names `fl`, `fr`, `rl`, `rr`, `rear`).
- Mega frame `0x04` (Mega to Pi, MTF-02P optical flow + ToF) is NOT USED since 2026-12-15 (the sensor is on the Pi UART, `MICOLINK_ENABLE 0`; frame `0x20` is likewise not sent, `IMU_ENABLE 0`). Format if the sensor moves back to the Mega: `LEN` = 12, forwarded by the Mega from the MicoLink parser (`firmware/mega_controller/include/micolink.h`, `FlowPacket`) at most every 40 ms. `serial_bridge_node` turns it into `/vo_speed` only with `enable_flow_vo:=true`. The field layout is in `docs/mega_protocol.md`; baud, level shifting and axis signs are UNVERIFIED.
- Frame `0x01` carries no real ticks: the rover has no wheel encoders, so the tick fields are 0 and only `seq` and the E-stop state are meaningful.

- `0x12` SoftEstop (Pi -> Mega): `LEN` = 1, payload `1` = latch software E-stop, `0` = clear. `serial_bridge_node` sends it on every `/estop` change and re-sends it at 2 Hz once `/estop` has been seen. The Mega latches on a `1` or on an open hardware E-stop circuit (pin 30, normally-closed switch to GND), freezes the arm and zeroes the motors, and clears only on a `0` frame while the pin reads healthy.
- `0x20` IMUData is NOT sent while the BNO085 has reported nothing for more than 100 ms.

### Heartbeat & Failsafe:
The low-level firmware (the Mega; previously the ESP32 motor board, now retired) **MUST** implement a 500ms watchdog on `0x10` (`/cmd_vel`). If no valid motion packet is received within 500ms, the Mega automatically sets both motor PWM outputs (left pin 5, right pin 6) to 0 (MD20Amp: PWM low = brake).

---

## 6. VERIFICATION PROTOCOL ("Done Means It Ran")

1. **Static Validation**: Run `python3 tools/validation/validate_workspace.py` before every commit. Zero errors allowed.
2. **Build Validation**:
   ```bash
   source /opt/ros/jazzy/setup.bash
   colcon build --symlink-install
   ```
   Must compile with 0 errors and 0 warnings from our own packages. The vendored `sllidar_ros2` SDK gives known `-Wpedantic` "zero-size array" warnings (seen on 2026-12-06 and in `docs/bringup/BRINGUP_GUIDE.md` section 9).
3. **Execution Validation**:
   Never claim a node or pipeline works without proving it:
   - Check topics: `ros2 topic list`
   - Check rates: `ros2 topic hz /topic_name`
   - Check output: `ros2 topic echo /topic_name --once`
4. **Use Installed Skills**:
   Use the verified skills in `.agents/skills/` (`ros2-development`, `ros2-troubleshooting`, `ros2-microros`) for standard workflows and runtime diagnostics.
