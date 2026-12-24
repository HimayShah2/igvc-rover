# IGVC Rover: Next-Level Visual Simulation Architecture

**Audience**: Software & Autonomy Engineers (CS Division)  
**Environment**: ROS 2 Jazzy Jalisco on Ubuntu 24.04 (Ubuntu 22.04 with Docker was never tried: ASSUMED)  
**Target Hardware Emulated**: Rocker-Bogie 6WD Rover + arm (the simulator model has a wrist joint that the software holds fixed: the real arm is 3-DOF; off by default, `arm_enabled:=true`) + RPLiDAR C1 + BNO085 IMU + RPi Cam 3 Wide stub  

---

## 1. Executive Overview

This visual simulation suite allows you to test, visualize, and debug the entire IGVC Autonomous Rover stack on your personal Linux laptop without needing physical hardware. 

You can visually monitor:
1. **Gazebo Harmonic 3D World**: High-fidelity competition terrain with start gates, boundary lanes, traffic cones, barrels, a bridge with entry / exit ramps and an inclined ramp (about 12°, pitch 0.21 rad in `igvc_arena.sdf`), a dark tunnel, traffic signs, QR code posts, and graspable canister payloads. Sign and signal poles are 9 cm in diameter on 0.35 m square base plates (`tools/sim/gen_block1_world.py`, `competition_world.py`).
2. **RViz2 Visual Cockpit**:
   - 3D Rover URDF model with live rocker-bogie wheel rotation.
   - Rainbow-by-distance 2D LiDAR scan returns (`/scan`).
   - Dynamic 3D Obstacle safety cylinders with collision inflation boundaries.
   - **Force vectors (display only)**: `visual_telemetry_node` still draws APF-style arrows (named `apf_*` in its code). They are an illustration computed in that node. The rover does NOT steer by them: the real planner is the rollout planner (`local_planner_node`, `CLAUDE.md` section 4C; APF is retired). Do not tune from these arrows.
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
  - The rover drives toward the active waypoint (`/target_waypoint`) and goes around barrels and cones with the rollout planner (`local_planner_node`).
  - The green, red and cyan arrows of `visual_telemetry_node` are an illustration only (the old APF force law with its 1.8 m influence radius): the planner does not use them, so a red arrow does not explain why the rover turned.
* **Pass criteria**: use the numbers of the stage suites, not this guide: no contact (`s1_navigation.py`, `s9_mission.py`: clearance not below 0.02 m while moving) and the tape rules in `tools/validation/robust/tape_check.py`. The old "clearance 0.40 m from all barrels" rule belonged to the APF planner and is not checked by any suite.

### Scenario 2: Dynamic Moving Obstacle Avoidance
* **What you see**:
  - In the 3D arena, the purple cylinder (`dynamic_obstacle`, placed at (20.0, -10.0) in `igvc_arena.sdf`) may not move on its own: its TrajectoryFollower pushes with a force that is close to the ground friction, and a larger force makes the cylinder tumble (earlier note, 25 N against 44 N; not re-measured). The mission test worlds (`tools/sim/`) build their own movers.
  - The moving-obstacle test `tools/validation/robust/s3_dynamic.py` (S3) moves a kinematic cylinder with the Gazebo set_pose service instead. The pass counts in older versions of this guide (2/8) were from before the wait-and-dash fix (`crossing_wait.py`, commit 7192818) and are not current: run the suite to get a number. Moving obstacles are only placed on straight sections (owner decision 2026-12-04).
  - The planner handles a crossing mover by wait-and-dash: stop before the band, confirm motion at rest, learn the period, dash 0.2 s after it passes. On PoC benchmark maps 2 and 5 the rover holds before the mover until the run times out (short patrols).

### Scenario 3: Incline Ramp & Skid-Steer Slip
* **What you see**:
  - Rover approaches the grey ramp at $x \approx 19.5\text{ m}$ ($y = -2.5\text{ m}$), tilted about 12° (pitch 0.21 rad in `igvc_arena.sdf`; the ramp-angle sweep `s10_ramp_sweep.py` covers other angles).
  - On the ramp the wheels can slip. The floating 3D HUD shows `/slip_ratio` (the value `18.5 %` of earlier versions was an example, not a measurement). The slip detector needs `/vo_speed` (the simulated flow sensor is on by default): without it the ratio stays 0.
  - `task_state_machine_node` enters `TERRAIN_CROSSING` when `traction_loss` is true and limits the speed.

### Scenario 4: Dark Tunnel Navigation (Loss of GPS / Low Light)
* **What you see**:
  - The rover enters the enclosed tunnel underpass at $x = 25.0\text{ m}$.
  - LiDAR detects both left and right walls ($1.2\text{ m}$ spacing).
  - The rollout planner keeps the swept footprint clear of both tunnel walls, which keeps the rover near the centre line. (The red arrows on the display are only an illustration, not the planner.)

### Scenario 5: Smart Decision Zone (Signpost Recognition)
* **What you see**:
  - At $x = 28.0\text{ m}$, the rover approaches a signpost with a divider wall.
  - The camera node detects the blue signboard, runs consensus verification, and selects the designated branch.

### Scenario 6: Robotic Arm Pick-and-Place Demonstration (arm off by default)
* **Start with the arm on**: `ros2 launch igvc_simulation visual_simulation.launch.py arm_enabled:=true` (the default is `false`: no arm nodes and no payload stage; `[4]` publishes `/arm_cmd` directly and was not checked with the arm off).
* **In the Controller**: Press `[4]`.
* **What you see in Gazebo & RViz**:
  - Rover stops adjacent to the pedestal ($x \approx 35.0, y \approx 0.0$).
  - The arm reaches, closes the gripper on the red canister payload, lifts it and places it on the holding area beside the arm base on the deck (`grasp_plan.HOLDING_AREA`, ASSUMED; not "behind" the arm), then folds and stows. The sequence is the one-shot pick of `CLAUDE.md` section 4D (the older posture names `POSTURE_READY` / `POSTURE_LOW_REACH` are from the first version).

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
