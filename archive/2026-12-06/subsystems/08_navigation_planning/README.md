# Subsystem 08: Navigation & Motion Planning Bringup

> **Update 2026-11-26:** the local planner is now a rollout (DWA/DWB-style) planner with world-frame obstacle memory, not APF. See `CLAUDE.md` section 4C and `docs/UPDATES.md` section 7. The APF material below is historical (it is the report's design).

## 1. Subsystem Scope
This stage brings up the Artificial Potential Field (APF) local path planner and high-level autonomous mission state machine:
- Real-time repulsive obstacle avoidance using clustered 2D LiDAR centroids on `/obstacle_list`.
- Attractive waypoint navigation toward current target goal on `/target_waypoint`.
- Local minima escape mechanism: Injects an orthogonal perturbation angle $\delta\theta \in [\pm 30^\circ, \pm 60^\circ]$ if total forces cancel out.
- Command velocity output on `/cmd_vel` clamped to safe linear speed $v \le 0.8$ m/s and angular velocity $\omega \le 1.4$ rad/s.

---

## 2. Artificial Potential Field Mathematics
Total steering force vector $\vec{F}_{\text{total}} = \vec{F}_{\text{att}} + \sum \vec{F}_{\text{rep}, j}$:
- **Attractive Force**:
  $$\vec{F}_{\text{att}} = k_{\text{att}} \cdot (\vec{p}_{\text{goal}} - \vec{p}_{\text{rover}})$$
- **Repulsive Force** (for each obstacle $j$ within influence threshold $d_0 = 1.8$ m):
  $$\vec{F}_{\text{rep}, j} = \begin{cases} k_{\text{rep}} \left( \frac{1}{d_j} - \frac{1}{d_0} \right) \frac{1}{d_j^2} \hat{u}_{\text{rover} \to \text{obstacle}, j} & \text{if } d_j \le d_0 \\ 0 & \text{otherwise} \end{cases}$$

---

## 3. How to Bring Up Planner in Isolation

### Step 1: Launch Local Planner & Mission State Machine
```bash
ros2 launch subsystems/08_navigation_planning/bringup_planner.launch.py
```
Starts `local_planner_node` and `task_state_machine_node`.

### Step 2: APF Force Field & Avoidance Verification
In a second terminal:
```bash
python3 subsystems/08_navigation_planning/test_apf_forces.py
```
This utility:
1. Publishes a target waypoint at $(x=5.0, y=0.0)$.
2. Injects a simulated obstacle barrel directly in the path at $(x=2.5, y=0.0)$.
3. Monitors the resulting `/cmd_vel` trajectory.
4. Confirms that angular velocity $\omega \ne 0$ steers the rover around the obstacle with $> 0.40$ m clearance.

---

## 4. Pass / Fail Criteria
- **Pass**:
  - `/cmd_vel` output remains smooth without high-frequency oscillations.
  - Obstacle repels rover cleanly without stopping dead in front of it.
  - Rover decelerates smoothly within $0.20$ m of the target waypoint.
- **Fail**:
  - Rover oscillates violently left-to-right: Reduce $k_{\text{rep}}$ (from 2.8 to 1.8) or increase repulsive influence distance $d_0$.
