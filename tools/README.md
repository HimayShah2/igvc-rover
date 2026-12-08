# Gazebo Harmonic 3D GUI — Stage Launch Guide

Use the single helper script [run_gazebo_gui.sh](run_gazebo_gui.sh) to open `igvc_arena.sdf` in the Gazebo Harmonic 3D GUI and position `igvc_rover` directly at any stage.

## Prerequisites

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Make sure the script is executable (only needed once):

```bash
chmod +x tools/run_gazebo_gui.sh
```

> **Laptop / VM Graphics Note:** If native OpenGL fails or crashes in Gazebo, append `--software-gl` to any command below to enable Mesa `llvmpipe` software rendering.

---

## Quick Launch Commands by Stage

All stage commands launch `igvc_simulation/simulation.launch.py gui:=true` and reposition `igvc_rover` after spawn via `/world/igvc_arena/set_pose`. Add `--no-stack` if you want to inspect the 3D scene without autonomy moving the rover.

| Stage | Command | World Pose `(x, y, z, yaw)` | What Opens in 3D GUI |
| :--- | :--- | :--- | :--- |
| **Full Arena (Origin)** | `./tools/run_gazebo_gui.sh start` | `(0.0, 0.0, 0.15, 0.0)` | Start gate & full competition arena |
| **Stage 1 — Lane & Turn** | `./tools/run_gazebo_gui.sh stage1` | `(0.0, 0.0, 0.15, 0.0)` | Carpet path, `cone_1`, left turn, two-tape corridor |
| **Stage 2 — Static Obstacles** | `./tools/run_gazebo_gui.sh stage2` | `(5.5, 0.0, 0.15, 0.0)` | Cones, `barrel_1`, `crate_1` slalom zone |
| **Stage 3a — Narrow Bridge** | `./tools/run_gazebo_gui.sh stage3a` | `(13.5, -2.5, 0.15, 0.0)` | Elevated `10 ft x 4 ft` bridge with entry/exit ramps & curbs |
| **Stage 3b — Inclined Ramp** | `./tools/run_gazebo_gui.sh stage3b` | `(18.25, -2.5, 0.15, 0.0)` | Ramp up, plateau, and ramp down (`ramp_up` / `ramp_down`) |
| **Stage 3c — 15 ft Tunnel** | `./tools/run_gazebo_gui.sh stage3c` | `(24.1, -2.6, 0.15, 0.0)` | Enclosed `15 ft x 4 ft x 5 ft` tunnel corridor |
| **Terrain — Rough & Slick** | `./tools/run_gazebo_gui.sh terrain` | `(29.8, -2.0, 0.15, 0.0)` | Bump blocks (`rough_patch`) & low-friction `slick_tile_zone` |
| **Stage 4 — Decision Zone** | `./tools/run_gazebo_gui.sh stage4` | `(26.2, 4.1, 0.15, 0.0)` | `decision_signpost` (`qr_branch_left`), `checkpoint_04`, `branch_divider` |
| **Checkpoint 02 QR Post** | `./tools/run_gazebo_gui.sh cp02` | `(11.0, 3.8, 0.15, 0.0)` | `checkpoint_02` QR pylon (`IGVC_CP_02`) |
| **Traffic — Red STOP Sign** | `./tools/run_gazebo_gui.sh stop` | `(22.7, 1.5, 0.15, 0.0)` | Textured octagonal `stop_sign` (`sign_stop.png`) |
| **Traffic — 3-Lens Signal** | `./tools/run_gazebo_gui.sh signal` | `(25.2, 3.0, 0.15, 0.0)` | 3-lens `traffic_signal` mast (red/amber/green) |
| **Stage 5 — Dynamic Obstacle** | `./tools/run_gazebo_gui.sh stage5` | `(14.5, 0.0, 0.15, 0.0)` | Oscillating `dynamic_obstacle` patrolling across path. The stack ignores movers unless `movers_enabled:=true` (default `false`, PoC) |
| **Stage 6 — Arm Grasp (the PoC has no arm: `arm_enabled` defaults to false; the simulator URDF keeps a wrist joint that the software holds fixed)** | `./tools/run_gazebo_gui.sh stage6` | `(34.55, 0.0, 0.15, 0.0)` | `payload_pedestal` & graspable `payload_object` canister |
| **Stage 7 — Parking Bay** | `./tools/run_gazebo_gui.sh stage7` | `(39.5, -5.0, 0.15, 0.0)` | 4-pylon precision parking bay (`42.0, -5.0`) |
| **Underpass & Turn Signs** | `./tools/run_gazebo_gui.sh underpass` | `(44.5, 0.0, 0.15, 0.0)` | Overhead `underpass` + left/right arrow signs |

---

## Visual Cockpit, Inspect-Only & RViz Modes

- **Gazebo 3D + RViz2 Visual Cockpit (display-only force arrows, trajectory trail, HUD; the real planner is the rollout planner, not APF):**
  ```bash
  ./tools/run_gazebo_gui.sh stage1 --visual
  ```
- **Gazebo 3D + RViz2 + 4-Quadrant OpenCV Live Vision Cockpit:**
  ```bash
  ./tools/run_gazebo_gui.sh stage4 --cockpit
  ```
- **Inspect 3D Geometry Without Autonomy Moving the Rover:**
  ```bash
  ./tools/run_gazebo_gui.sh stage3a --no-stack
  ```
- **Force Software OpenGL (`llvmpipe`):**
  ```bash
  ./tools/run_gazebo_gui.sh stage6 --software-gl
  ```
- **Send a Goal or Teleop Manually Once Open (Terminal 2):**
  ```bash
  source /opt/ros/jazzy/setup.bash && source install/setup.bash
  python3 tools/simulation/interactive_mission_controller.py
  ```
