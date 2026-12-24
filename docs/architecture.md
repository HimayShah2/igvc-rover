# System Architecture & ROS 2 Computation Graph
> **GUJCOST Robofest 6.0 IGVC Autonomous Rover — Software Subsystem Topology**
> Target Middleware: **ROS 2 Jazzy Jalisco on Ubuntu 24.04 LTS (aarch64)**.

---

## 1. High-Level Subsystem Topology

```
+-----------------------------------------------------------------------------------+
|                            PERCEPTION LAYER (10-30 Hz)                            |
|                                                                                   |
|   +-----------------------+     +------------------------+                        |
|   |  CameraPerceptionNode |     |   LidarObstacleNode    |                        |
|   |  (Adaptive Illum,     |     |   (2D Range Scans,     |                        |
|   |   Homography, Signs)  |     |    Centroid Clustering)|                        |
|   +-----------┬-----------+     +------------┬-----------+                        |
|               │                              │                                    |
|               │ /qr_detection                │ /obstacle_list                     |
|               │                              │                                    |
|               ▼                              ▼                                    |
|   +──────────────────────────────────────────────────────+                        |
|   |                DynamicObstacleNode                   |                        |
|   |     (Temporal Velocity Tracking & Path Prediction)   |                        |
|   +──────────────────────────┬───────────────────────────+                        |
+------------------------------┼────────────────────────────────────────────────────+
                               │ /dynamic_obstacles
                               │
+------------------------------▼────────────────────────────────────────────────────+
|                           LOCALIZATION LAYER (50 Hz)                              |
|                                                                                   |
|   +-----------------------+     +------------------------+                        |
|   |    BNO085IMUNode      |     | CheckpointCorrection   |                        |
|   |  (100 Hz Fused Yaw)   |     | (LiDAR landmark fix)   |                        |
|   +-----------┬-----------+     +------------┬-----------+                        |
|               │ /imu/data                    │ /checkpoint_correction             |
|               ▼                              ▼                                    |
|   +──────────────────────────────────────────────────────+                        |
|   |                  PoseEstimatorNode                   |                        |
|   |  (50 Hz DR: flow/IMU speed + LiDAR landmark fix)     |                        |
|   +──────────────────────────┬───────────────────────────+                        |
+------------------------------┼────────────────────────────────────────────────────+
                               │ /pose (50 Hz)
                               │
+------------------------------▼────────────────────────────────────────────────────+
|                      DECISION & PLANNING LAYER (10-20 Hz)                         |
|                                                                                   |
|   +──────────────────────────────────────────────────────+                        |
|   |                 TaskStateMachineNode                 |                        |
|   |   (INIT -> NAVIGATE -> DECISION -> GRASP -> PARK)    |                        |
|   +──────────────────────────┬───────────────────────────+                        |
|                              │ /target_waypoint (Event)                           |
|                              ▼                                                    |
|   +──────────────────────────────────────────────────────+                        |
|   |                 LocalPlannerNode                     |                        |
|   |  (rollout planner: sample and score (v, w) arcs)     |                        |
|   +──────────────────────────┬───────────────────────────+                        |
+------------------------------┼────────────────────────────────────────────────────+
                               │ /cmd_vel (20 Hz)
                               │
+------------------------------▼────────────────────────────────────────────────────+
|                       EXECUTION & ACTUATION LAYER                                 |
|                                                                                   |
|   +-----------------------+     +------------------------+                        |
|   |    SerialBridgeNode   |     |    ArmManipulatorNode  |                        |
|   | (Binary UART Protocol)|     | (IK Solver & Seq; PoC: off) |                        |
|   +-----------┬-----------+     +------------┬-----------+                        |
|               │                              │                                    |
|               │ UART 115200                  │ /arm_cmd                           |
|               ▼                              ▼                                    |
|   [ Arduino Mega 2560 ]      [ Arm servos (PoC: arm off) ]                 |
+-----------------------------------------------------------------------------------+
```

> Note on the diagram (2026-12-06, doc audit): it is a simplified sketch and the box names are class-style names, not ROS node names. The real node names are `camera_node`, `lidar_obstacle_node`, `dynamic_obstacle_node`, `pose_estimator_node`, `checkpoint_correction_node`, `task_state_machine_node`, `local_planner_node`, `serial_bridge_node` and `arm_manipulator_node` (plus `arm_ik_solver_node`). There is no `BNO085IMUNode`: `/imu/data` comes from `serial_bridge_node` (the BNO085 on the Mega, default), or from `bno085_i2c_node` / `bno08x_driver` (`imu_source`). `/qr_detection` is read by `task_state_machine_node` (route choice), not by `checkpoint_correction_node`. The sketch leaves out `lane_estimator_node`, `slip_detector_node`, `occupancy_grid_mapping_node` and `visual_odometry_node`, and the flow sensor path (`/vo_speed`).

> Update (2026-12-08, checked against the code): the sketch above still leaves out these nodes and paths.
> * Two cameras. `camera_node` reads `/camera/image_raw` (top camera: OpenCV sign and traffic-light detector in `igvc_perception/sign_detect.py`, QR route codes, payload) and publishes `/camera/image_annotated` with the detector boxes. With `down_camera:=true` a second USB webcam publishes `/camera_down/image_raw` (`v4l2_camera`), `lane_estimator_node` reads it (parameter `down_camera`) and publishes `/lane_offset_v2` and `/lane_tape_points`, and `camera_node` runs with `lane_enabled:=false` (one job per camera). With `down_camera:=false` the top camera does both.
> * `serial_bridge_node` also publishes `/ultrasonic/{fl,fr,rl,rr,rear}` (`sensor_msgs/Range`, Mega frame `0x05`) and `/estop` (from the E-stop byte of frame `0x01`, merged with software latches). `local_planner_node` uses the ultrasonic ranges as obstacle points, and pauses on `/estop` (zero `/cmd_vel`). `task_state_machine_node` pauses on `/estop` too.
> * `local_planner_node` imports pure helper modules: `narrow_centre.py` (centring and guard on a bridge), `narrow_staging.py` (staging before the ramp), `detour_recovery.py` (reverse-commit), `approach_limits.py` (turn-rate and parking speed caps), `tilt_gate.py` (no tape recording while tilted), `sensor_use.py` (counters), `mover_definition.py` and `mover_model.py` (movers, off with `movers_enabled:=false`), `crossing_wait.py`, `ultrasonic_avoidance.py`. `checkpoint_correction_node` uses `igvc_localization/fix_gate.py` for the landmark fix.
> * With `arm_enabled:=false` the simulated and RViz model has no arm links (xacro argument `with_arm`).
> * Arm (2026-12-23, checked against the code): `task_state_machine_node` publishes `/arm_cmd` (waypoints) and `serial_bridge_node` turns it into Mega frame `0x11`; `0x13` ArmConfig and the 5 Hz `0x11` repeat are sent by the bridge too. `arm_manipulator_node` (legacy IK sequence, `/arm/status`) runs only in the simulation launches and is idle unless its pickup service is called; `rover_bringup` starts only `arm_ik_solver_node`. The payload range comes from the LiDAR (`/obstacle_list`), the bearing from `/payload_target`.
> * Offline tools: `tools/calibration/camera_intrinsics.py` and `camera_mount.py` (checkerboard), `tools/validation/signs/eval_datasets.py` (sign detector on road-sign photos).
> All of it ran in the simulator and in unit tests only. Nothing ran on the real rover.

---

## 2. QoS (Quality of Service) Profiles & Rate Contracts

To ensure deterministic communication without queue latency or dropped telemetry:

| Topic Name | Message Type | Publication Rate | Reliability | Durability | History Depth |
| :--- | :--- | :---: | :---: | :---: | :---: |
| `/cmd_vel` | `geometry_msgs/Twist` | 10-20 Hz | Reliable | Volatile | Keep Last (10) |
| `/pose` | `geometry_msgs/PoseStamped` | 50 Hz | Reliable | Volatile | Keep Last (10) |
| `/scan` | `sensor_msgs/LaserScan` | 10 Hz | publisher (`sllidar_node`): Reliable, Keep Last (10). Subscribers in `src/`: `qos_profile_sensor_data` (Best Effort, Keep Last (5)); a Reliable publisher matches a Best Effort subscriber | Volatile | see left |
| `/imu/data` | `sensor_msgs/Imu` | 100 Hz | Best Effort (`qos_profile_sensor_data`) | Volatile | Keep Last (5) |
| `/encoder_state` | `igvc_msgs/EncoderState`| 50 Hz (seq + E-stop only: no wheel encoders) | Reliable | Volatile | Keep Last (10) |
| `/target_waypoint`| `geometry_msgs/PoseStamped`| Event-driven | Reliable | Volatile | Keep Last (10) |
| `/qr_detection` | `igvc_msgs/QRDetection` | Event-driven | Reliable | Volatile | Keep Last (10) |
| `/arm_cmd` | `igvc_msgs/ArmCommand` | Event-driven | Reliable | Volatile | Keep Last (10) |
| `/arm_feedback` | `igvc_msgs/ArmFeedback` | 20 Hz (Mega frame 0x02 v2: the ramp estimate) | Reliable | Volatile | Keep Last (10) |

Source of this table: the `create_publisher` / `create_subscription` calls in `src/` (read 2026-12-06). It is NOT a runtime measurement. The old table listed Transient Local for `/target_waypoint` and `/arm_cmd` and other depths: the code does not do that. Some topics (`/planner_pause`, `/target_heading`, `/speed_limit`) are latched (Transient Local) in code. A QoS PASS proves compatibility only, not that data arrived. To check a live topic, run (exit 0 = all pairs compatible, 1 = a definite mismatch, 2 = inconclusive or no ROS):

```bash
python3 .agents/skills/ros2-troubleshooting/scripts/check_qos_compat.py --topic /scan
```

`ros2 topic echo` negotiates its own QoS and cannot answer this question.

---

## 3. Finite State Machine (FSM) Transitions

The master mission arbitrator ([task_state_machine_node.py](../src/igvc_planning/igvc_planning/task_state_machine_node.py)) operates as an event-driven hierarchical state machine:

```
               [ 0. INIT ]
                    │
                    ▼ (Pose initialized)
           [ 1. NAVIGATE ] <───────────────────────────┐
            │        │                                 │
 (Traction  │        │ (Traffic Red /                  │
  Loss)     │        │  Stop Sign)                     │ (Hold cleared /
            │        ▼                                 │  Stop timeout)
            │   [ 2. TRAFFIC_STOP ] ───────────────────┤
            │                                          │
            │ (Dynamic Obs Detected)                   │ (Path cleared
            ▼                                          │  for 1.5s)
       [ 3. DYNAMIC_STOP ] ────────────────────────────┘
            │
            │ (Reached Decision Zone Waypoint)
            ▼
       [ 4. DECISION_ZONE ] ──> (Scan QR/Sign) ──> Pick the route: LEFT / RIGHT / STRAIGHT
            │
            │ (Reached Payload Waypoint)
            ▼
       [ 5. PAYLOAD_GRASP ] ──> (fixed-pose waypoint grab into payload-area slots; only with arm_enabled:=true) ──> Stow Arm
            │
            │ (Reached Parking Waypoint)
            ▼
       [ 6. PARKING ]       ──> (position within `park_tol_m` 0.08 m and yaw within `park_yaw_tol_rad` 0.10 rad, `task_state_machine_node`)
            │
            │ (Return Origin Waypoint)
            ▼
       [ 7. COMPLETED ]     ──> (Neutral Electronic Brake Disarmed)
```

> Note on the diagram above (2026-12-06): it is a simplified picture. The real states in `CompetitionState` (`task_state_machine_node.py`) are INIT, IDLE (`require_route` is set and no route was given: nothing is published), NAVIGATE, DYNAMIC_STOP, TERRAIN_CROSSING (on slip), DECISION_ZONE, PAYLOAD_GRASP, PARKING, RETURN_HOME, COMPLETED and EMERGENCY_STOP. `RETURN_HOME` is in the enum but no code ever sets it (not implemented): the diagram's return-to-origin step is only a waypoint list entry. A traffic or STOP-sign hold is a timer flag inside the node (`traffic_stop`), not a separate state. A crossing mover is handled by the planner (`crossing_wait.py`, wait-and-dash). The QR code only selects the route; it never corrects the pose. The PoC runs without the arm, so PAYLOAD_GRASP is skipped when `arm_enabled` is false (parameter comment in `task_state_machine_node.py`).
