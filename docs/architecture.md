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
|   |  (100 Hz Fused Yaw)   |     | (Event-triggered Tag)  |                        |
|   +-----------┬-----------+     +------------┬-----------+                        |
|               │ /imu/data                    │ /checkpoint_correction             |
|               ▼                              ▼                                    |
|   +──────────────────────────────────────────────────────+                        |
|   |                  PoseEstimatorNode                   |                        |
|   |     (50 Hz Continuous DR + Absolute Landmark Reset)  |                        |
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
|   |                  LocalPlannerNode (rollout)                 |                        |
|   |  (Attractive Goal Pull + Repulsive Obstacle Barrier) |                        |
|   +──────────────────────────┬───────────────────────────+                        |
+------------------------------┼────────────────────────────────────────────────────+
                               │ /cmd_vel (20 Hz)
                               │
+------------------------------▼────────────────────────────────────────────────────+
|                       EXECUTION & ACTUATION LAYER                                 |
|                                                                                   |
|   +-----------------------+     +------------------------+                        |
|   |    SerialBridgeNode   |     |    ArmManipulatorNode  |                        |
|   | (Binary UART Protocol)|     | (4-DOF IK Solver & Seq)|                        |
|   +-----------┬-----------+     +------------┬-----------+                        |
|               │                              │                                    |
|               │ UART 115200                  │ /arm_cmd                           |
|               ▼                              ▼                                    |
|       [ ESP32 Motor Core ]          [ 4-DOF Arm Servos ]                          |
+-----------------------------------------------------------------------------------+
```

---

## 2. QoS (Quality of Service) Profiles & Rate Contracts

To ensure deterministic communication without queue latency or dropped telemetry:

| Topic Name | Message Type | Publication Rate | Reliability | Durability | History Depth |
| :--- | :--- | :---: | :---: | :---: | :---: |
| `/cmd_vel` | `geometry_msgs/Twist` | 20 Hz | Reliable | Volatile | Keep Last (1) |
| `/pose` | `geometry_msgs/PoseStamped` | 50 Hz | Reliable | Volatile | Keep Last (5) |
| `/scan` | `sensor_msgs/LaserScan` | 10 Hz | Best Effort | Volatile | Keep Last (2) |
| `/imu/data` | `sensor_msgs/Imu` | 100 Hz | Best Effort | Volatile | Keep Last (5) |
| `/encoder_state` | `igvc_msgs/EncoderState`| 50 Hz | Reliable | Volatile | Keep Last (5) |
| `/target_waypoint`| `geometry_msgs/PoseStamped`| Event-driven | Reliable | Transient Local | Keep Last (1) |
| `/qr_detection` | `igvc_msgs/QRDetection` | Event-driven | Reliable | Volatile | Keep Last (10) |
| `/arm_cmd` | `igvc_msgs/ArmCommand` | Event-driven | Reliable | Transient Local | Keep Last (1) |
| `/arm_feedback` | `igvc_msgs/ArmFeedback` | 10 Hz | Reliable | Volatile | Keep Last (2) |

---

## 3. Finite State Machine (FSM) Transitions

The master mission arbitrator ([task_state_machine_node.py](file:///home/mouse/igvc_rover_ws/src/igvc_planning/igvc_planning/task_state_machine_node.py)) operates as an event-driven hierarchical state machine:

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
       [ 4. DECISION_ZONE ] ──> (Scan QR/Sign) ──> Inject Left/Right Branch
            │
            │ (Reached Payload Waypoint)
            ▼
       [ 5. PAYLOAD_GRASP ] ──> (4-DOF IK Pick & Place) ──> Stow Arm
            │
            │ (Reached Parking Waypoint)
            ▼
       [ 6. PARKING ]       ──> (Terminal Axis Precision Alignment <= 0.05m)
            │
            │ (Return Origin Waypoint)
            ▼
       [ 7. COMPLETED ]     ──> (Neutral Electronic Brake Disarmed)
```
