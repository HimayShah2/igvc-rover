# IGVC Rover: Next-Level Visual Simulation Architecture

**Audience**: Software & Autonomy Engineers (CS Division)  
**Environment**: ROS 2 Jazzy Jalisco on Ubuntu 24.04 (or Ubuntu 22.04 with Docker / Jazzy)  
**Target Hardware Emulated**: Rocker-Bogie 6WD Rover + 4-DOF Arm + RPLiDAR C1 + BNO085 IMU + RPi Cam 3 Wide  

---

## 1. Executive Overview

This visual simulation suite allows you to test, visualize, and debug the entire IGVC Autonomous Rover stack on your personal Linux laptop without needing physical hardware. 

You can visually monitor:
1. **Gazebo Harmonic 3D World**: High-fidelity competition terrain with start gates, boundary lanes, traffic cones, barrels, an inclined ramp (15°), a dark tunnel, traffic signs, QR code posts, and graspable canister payloads.
2. **RViz2 Visual Cockpit**:
   - 3D Rover URDF model with live rocker-bogie wheel rotation.
   - Rainbow-by-distance 2D LiDAR scan returns (`/scan`).
   - Dynamic 3D Obstacle safety cylinders with collision inflation boundaries.
   - **Force vectors (display only)**: `visual_telemetry_node` still draws APF-style arrows (named `apf_*` in its code). They are an illustration computed in that node. The rover does NOT steer by them: the real planner is the rollout planner (`local_planner_node`, `CLAUDE.md` section 4.C; APF is retired). Do not tune from these arrows.
     - **Bright Green Arrow**: Attractive pull vector toward the active waypoint.
     - **Bright Red Arrows**: Repulsive push vectors from nearby obstacles.
     - **Bright Cyan Arrow**: Resultant commanded steering vector.
   - **Golden Trajectory Trail (`/rover_path`)**: Continuous history of where the rover has driven.
   - **Floating 3D Text HUD**: Suspended directly above the rover, displaying live speed ($v$), heading ($\theta$), slip ratio ($s$), and mission state.
3. **4-Quadrant Live Vision Cockpit**:
   - Quad 1: Forward Camera Feed with detected lane overlays, traffic sign bounding boxes, and QR codes.
   - Quad 2: Bird's Eye View (Inverse Perspective Mapping - IPM) flat ground plane corridor.
   - Quad 3: Polar LiDAR Radar Plot with 360° range sweep and clustered obstacle distances.
   - Quad 4: Real-time Telemetry, Compass Gauge, and Mission FSM State.
4. **Web GCS Dashboard**: Full browser-based telemetry cockpit (`http://localhost:8080`).

---

## 2. Quickstart: One-Command Launch

Source the workspace and launch the master visual suite:
```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash

# Master Launch (Gazebo 3D + RViz2 Visual Cockpit + Autonomy Stack)
ros2 launch igvc_simulation visual_simulation.launch.py
```

### Optional Launch Flags:
* **With 4-Quadrant OpenCV Cockpit Window**:
  ```bash
  ros2 launch igvc_simulation visual_simulation.launch.py cockpit:=true
  ```
* **Headless Gazebo (Saves GPU/battery on thin-and-light laptops, RViz only)**:
  ```bash
  ros2 launch igvc_simulation visual_simulation.launch.py gui:=false
  ```

---

## 3. Interactive Scenario Controller (Terminal 2)

In a separate terminal, run the interactive mission controller to manipulate the rover, trigger scenarios, or drive with WASD:
```bash
python3 tools/simulation/interactive_mission_controller.py
```

```
=================================================================
 🎮 IGVC ROVER: INTERACTIVE VISUAL MISSION CONTROLLER
=================================================================
 [1] Autonomous Mode: Send Next Checkpoint Waypoint
 [2] Emergency Halt: Send Zero Velocity (v=0, w=0)
 [3] Inject Checkpoint QR Discovery (Simulate Vision Detection; a QR only selects the route, it does not correct the pose)
 [4] Trigger 4-DOF Robotic Arm Pick-and-Place Routine
 [5] Reset Arm to Stowed HOME Posture
 [T] Manual Keyboard Teleoperation (WASD Driving Mode)
 [Q] Quit Controller
=================================================================
```

---

## 4. How to Test the 6 Competition Scenarios Visually

### Scenario 1: Autonomous Lane Following & Obstacle Slalom
* **What you see in RViz**:
  - The green arrow pulls the rover forward toward Checkpoint #2.
  - As barrels and cones enter the 1.8m influence radius, red repulsive arrows push against the rover.
  - The cyan resultant vector steers the rover through the gap between obstacles without stopping.
* **Pass Criteria**: Clearance $\ge 0.40\text{ m}$ maintained from all barrels; zero collisions.

### Scenario 2: Dynamic Moving Obstacle Avoidance
* **What you see**:
  - In the 3D arena, the purple cylinder (`dynamic_obstacle`) at $x = 16.5\text{ m}$ does NOT move. Its TrajectoryFollower plugin (patrol $y = +2.0\text{ m}$ to $y = -1.4\text{ m}$) pushes with 25 N, which is below the ground friction of 44 N; raising the force makes the cylinder tumble.
  - The moving-obstacle test `tools/validation/robust/s3_dynamic.py` (S3) moves a kinematic cylinder with the Gazebo set_pose service instead. Result: 2/8 cases pass (same direction ahead, parked in lane). Failing cases include a slow crossing (passed in three runs, failed in the last full run), a fast crossing, a crossing close to the start, head-on in lane, two crossing patrols and a 45 deg crossing.
  - The planner handles moving obstacles by stop, measure, wait, cross.

### Scenario 3: 15° Incline Ramp & Skid-Steer Slip
* **What you see**:
  - Rover approaches the grey ramp at $x = 19.5\text{ m}$ tilted upward at 15°.
  - On the ramp, wheel slip increases. The floating 3D HUD displays: `Slip Ratio: 18.5%`.
  - `slip_detector_node` triggers caution throttle scaling, preventing wheel burnout.

### Scenario 4: Dark Tunnel Navigation (Loss of GPS / Low Light)
* **What you see**:
  - The rover enters the enclosed tunnel underpass at $x = 25.0\text{ m}$.
  - LiDAR detects both left and right walls ($1.2\text{ m}$ spacing).
  - The rollout planner keeps the swept footprint clear of both tunnel walls, which keeps the rover near the centre line. (The red arrows on the display are only an illustration, not the planner.)

### Scenario 5: Smart Decision Zone (Signpost Recognition)
* **What you see**:
  - At $x = 28.0\text{ m}$, the rover approaches a signpost with a divider wall.
  - The camera node detects the blue signboard, runs consensus verification, and selects the designated branch.

### Scenario 6: Robotic Arm Pick-and-Place Demonstration
* **In the Controller**: Press `[4]`.
* **What you see in Gazebo & RViz**:
  - Rover stops adjacent to the pedestal ($x = 35.0, y = 0.0$).
  - Arm transitions: `POSTURE_HOME` $\to$ `POSTURE_READY` $\to$ `POSTURE_LOW_REACH`.
  - Gripper closes on the red canister payload object.
  - Arm lifts the payload, deposits it in the rear cargo bay, and returns to `POSTURE_HOME`.

---

## 5. Visual Telemetry Reference (Color Legend)

```
        (Target Waypoint)
               ▲
               │  [Bright Green Arrow: Attractive Pull]
               │
          [ ROVER ] ──► [Cyan Arrow: Resultant Steering Direction]
               ▲
               │  [Bright Red Arrow: Repulsive Push]
               │
        (Obstacle Barrel)
```

| Visual Element | Display Type | Topic | Meaning |
| :--- | :--- | :--- | :--- |
| **Yellow Path Trail** | `nav_msgs/msg/Path` | `/rover_path` | Complete driving history and odometry stability |
| **LaserScan Rainbow** | `sensor_msgs/msg/LaserScan` | `/scan` | Raw 360° laser range returns (red = near, violet = far) |
| **Obstacle Bubble** | Red / Yellow Cylinder | `/visual_markers` | 3D clustered obstacle with safety clearance boundary |
| **Green 3D Arrow** | Arrow Marker | `/visual_markers` | Display-only attractive vector towards the active goal (not used by the planner) |
| **Red 3D Arrows** | Arrow Marker | `/visual_markers` | Display-only repulsive vectors from obstacles (not used by the planner) |
| **Cyan 3D Arrow** | Arrow Marker | `/visual_markers` | Active commanded motion direction |
| **Floating 3D Text** | View-Facing Text | `/visual_markers` | Live HUD showing speed, slip, yaw, and mission state |
| **Checkpoint Flags** | Green Pillars + Labels | `/visual_markers` | Global target checkpoints across arena |

---

## 6. Laptop Performance Optimization

If running on a thin-and-light laptop with integrated Intel/AMD graphics:
1. **Reduce Gazebo Render Load**:
   - Run Gazebo headless (`gui:=false`) and use RViz2 as your primary visual cockpit:
     ```bash
     ros2 launch igvc_simulation visual_simulation.launch.py gui:=false
     ```
2. **Force Mesa Software OpenGL (if GPU crashes)**:
   ```bash
   LIBGL_ALWAYS_SOFTWARE=1 ros2 launch igvc_simulation visual_simulation.launch.py
   ```
3. **Set RViz Fixed Frame**: Ensure Fixed Frame is set to `odom` (pre-configured in `rover_visual_cockpit.rviz`).
