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
| `/arm_feedback` | `igvc_msgs/ArmFeedback` | 10 Hz | Reliable | Volatile | Keep Last (10) |

Source of this table: the `create_publisher` / `create_subscription` calls in `src/` (read 2026-12-06). It is NOT a runtime measurement. The old table listed Transient Local for `/target_waypoint` and `/arm_cmd` and other depths: the code does not do that. Some topics (`/planner_pause`, `/target_heading`, `/speed_limit`) are latched (Transient Local) in code. A QoS PASS proves compatibility only, not that data arrived. To check a live topic, run (exit 0 = all pairs compatible, 1 = a definite mismatch, 2 = inconclusive or no ROS):

```bash
python3 .agents/skills/ros2-troubleshooting/scripts/check_qos_compat.py --topic /scan
```

`ros2 topic echo` negotiates its own QoS and cannot answer this question.

--- | :--- | :---: | :---: | :---: | :---: |
| `/cmd_vel` | `geometry_msgs/Twist` | 20 Hz | Reliable | Volatile | Keep Last (1) |
| `/pose` | `geometry_msgs/PoseStamped` | 50 Hz | Reliable | Volatile | Keep Last (5) |
| `/scan` | `sensor_msgs/LaserScan` | 10 Hz | Best Effort | Volatile | Keep Last (2) |
| `/imu/data` | `sensor_msgs/Imu` | 100 Hz | Best Effort | Volatile | Keep Last (5) |
| `/encoder_state` | `igvc_msgs/EncoderState`| 50 Hz (seq + E-stop only: no wheel encoders) | Reliable | Volatile | Keep Last (5) |
| `/target_waypoint`| `geometry_msgs/PoseStamped`| Event-driven | Reliable | Transient Local | Keep Last (1) |
| `/qr_detection` | `igvc_msgs/QRDetection` | Event-driven | Reliable | Volatile | Keep Last (10) |
| `/arm_cmd` | `igvc_msgs/ArmCommand` | Event-driven | Reliable | Transient Local | Keep Last (1) |
| `/arm_feedback` | `igvc_msgs/ArmFeedback` | 10 Hz | Reliable | Volatile | Keep Last (2) |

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
       [ 5. PAYLOAD_GRASP ] ──> (IK Pick & Place; only with arm_enabled:=true) ──> Stow Arm
            │
            │ (Reached Parking Waypoint)
            ▼
       [ 6. PARKING ]       ──> (Terminal Axis Precision Alignment <= 0.05m)
            │
            │ (Return Origin Waypoint)
            ▼
       [ 7. COMPLETED ]     ──> (Neutral Electronic Brake Disarmed)
```

> Note on the diagram above (2026-12-06): it is a simplified picture. The real states in `CompetitionState` (`task_state_machine_node.py`) are INIT, NAVIGATE, DYNAMIC_STOP, TERRAIN_CROSSING (on slip), DECISION_ZONE, PAYLOAD_GRASP, PARKING, RETURN_HOME, COMPLETED and EMERGENCY_STOP. A traffic or STOP-sign hold is a timer flag inside the node (`traffic_stop`), not a separate state. A crossing mover is handled by the planner (`crossing_wait.py`, wait-and-dash). The QR code only selects the route; it never corrects the pose. The PoC runs without the arm, so PAYLOAD_GRASP is skipped when `arm_enabled` is false (parameter comment in `task_state_machine_node.py`).
