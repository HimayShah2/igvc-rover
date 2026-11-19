# Development Roadmap & Task Tracker — IGVC Rover

> **Status Legend**: ⬜ Not started | 🟡 In progress | ✅ Done | 🔴 Blocked

---

## Phase 0: Scaffolding & Environment (Week 1)

| # | Task | Status | Owner | Notes |
|---|------|--------|-------|-------|
| 0.1 | Install Ubuntu 24.04 on RPi 5 | ✅ | — | Already running |
| 0.2 | Install ROS 2 Jazzy | ⬜ | — | Run `tools/setup_ros2_jazzy.sh` |
| 0.3 | Create workspace & package structure | 🟡 | — | Scaffolding in progress |
| 0.4 | Initialize git repo | ⬜ | — | `git init`, first commit |
| 0.5 | Install PlatformIO for ESP32 | ⬜ | — | `pip install platformio` |
| 0.6 | Set up udev rules for USB devices | ⬜ | — | RPLiDAR, ESP32s get persistent names |
| 0.7 | Verify `colcon build` succeeds with empty packages | ⬜ | — | Zero-warning build gate |
| 0.8 | Procure USB camera | ⬜ | — | See `docs/camera_recommendations.md` |

## Phase 1: Sensor Bring-Up (Weeks 2-3)

| # | Task | Status | Owner | Notes |
|---|------|--------|-------|-------|
| 1.1 | Flash ESP32 IMU bridge firmware | ⬜ | — | BNO085 I2C → USB serial |
| 1.2 | Verify BNO085 quaternion data on RPi | ⬜ | — | `ros2 topic echo /imu/data` |
| 1.3 | Install RPLiDAR ROS 2 driver | ⬜ | — | `ros-jazzy-rplidar-ros` or build from source |
| 1.4 | Verify LiDAR scan in RViz2 | ⬜ | — | `ros2 topic echo /scan` |
| 1.5 | Flash ESP32 motor controller firmware (1 motor) | ⬜ | — | Test single motor PID loop |
| 1.6 | Test encoder reading on ESP32 | ⬜ | — | Verify CPR matches 39,524 |
| 1.7 | Implement serial_bridge_node | ⬜ | — | Parse ESP32 frames into ROS topics |
| 1.8 | Camera node bring-up | 🔴 | — | Blocked on camera procurement |

## Phase 2: Localization (Weeks 3-4)

| # | Task | Status | Owner | Notes |
|---|------|--------|-------|-------|
| 2.1 | Implement pose_estimator_node | ⬜ | — | Dead-reckoning: encoders (distance) + IMU (heading) |
| 2.2 | Test pose estimation with manual push | ⬜ | — | Push rover, verify /pose tracks movement |
| 2.3 | Verify TF tree (odom → base_link) | ⬜ | — | `ros2 run tf2_tools view_frames` |
| 2.4 | Implement slip_detector_node | ⬜ | — | Compare encoder vs IMU-derived velocity |
| 2.5 | Implement checkpoint_correction_node | ⬜ | — | QR scan → position reset |
| 2.6 | Tune and validate in real-world test | ⬜ | — | Drive a known rectangle, check return error |

## Phase 3: Perception (Weeks 4-6)

| # | Task | Status | Owner | Notes |
|---|------|--------|-------|-------|
| 3.1 | Implement lidar_obstacle_node | ⬜ | — | Filter → polar→cartesian → cluster |
| 3.2 | Test obstacle detection with real objects | ⬜ | — | Place boxes, verify /obstacle_list |
| 3.3 | Implement camera_node (QR/AprilTag) | ⬜ | — | pyzbar/apriltag → /qr_detection |
| 3.4 | Implement dynamic_obstacle_node | ⬜ | — | Track centroids, compute velocity |
| 3.5 | Add YOLOv8-nano sign detection stub | ⬜ | — | CPU inference on RPi 5, benchmark FPS |
| 3.6 | Evaluate Hailo-8L accelerator for YOLO | ⬜ | — | Optional: 13 TOPS accelerator for RPi 5 |

## Phase 4: Planning & Control (Weeks 5-7)

| # | Task | Status | Owner | Notes |
|---|------|--------|-------|-------|
| 4.1 | Implement local_planner_node (APF) | ⬜ | — | Attractive + repulsive potential fields |
| 4.2 | Test APF with static obstacles | ⬜ | — | Drive toward waypoint, avoid boxes |
| 4.3 | Add local-minima escape heuristic | ⬜ | — | Random heading perturbation on stuck |
| 4.4 | Implement task_state_machine_node | ⬜ | — | Full FSM with all competition states |
| 4.5 | Test teleop (keyboard/joystick) | ⬜ | — | Verify /cmd_vel → motor response |
| 4.6 | Implement arm_ik_solver_node | ⬜ | — | 4-DOF closed-form IK |
| 4.7 | Full motor control (all 6 motors) | ⬜ | — | Skid-steer differential drive |

## Phase 5: Integration & Testing (Weeks 7-9)

| # | Task | Status | Owner | Notes |
|---|------|--------|-------|-------|
| 5.1 | Full system launch (all nodes) | ⬜ | — | `ros2 launch igvc_bringup rover_bringup.launch.py` |
| 5.2 | Autonomous waypoint following test | ⬜ | — | Drive to 3 waypoints with obstacles |
| 5.3 | Terrain challenge test | ⬜ | — | Ramp/rough surface with slip detection |
| 5.4 | Decision zone test | ⬜ | — | QR decode → route selection |
| 5.5 | Grasp test | ⬜ | — | Arm IK → pick up object |
| 5.6 | Full competition run simulation | ⬜ | — | End-to-end with timing |
| 5.7 | Reliability testing (10 consecutive runs) | ⬜ | — | Zero manual intervention target |

## Phase 6: Competition Prep (Week 10+)

| # | Task | Status | Owner | Notes |
|---|------|--------|-------|-------|
| 6.1 | Parameter tuning on competition surface | ⬜ | — | PID, APF gains, speed limits |
| 6.2 | Battery endurance test (35-min run) | ⬜ | — | Verify battery sizing |
| 6.3 | Emergency scenarios testing | ⬜ | — | E-stop, sensor failure, serial disconnect |
| 6.4 | Documentation for judges | ⬜ | — | Update report with final values |

---

## Critical Path

```
ESP32 firmware → serial_bridge → pose_estimator → local_planner → autonomous driving
     ↓
LiDAR driver → obstacle detection → planner integration
     ↓
Camera → QR detection → checkpoint correction → decision zone
```

**The serial_bridge_node is the keystone** — nothing works without reliable ESP32 ↔ RPi communication.
Focus efforts there first after basic sensor bring-up.
