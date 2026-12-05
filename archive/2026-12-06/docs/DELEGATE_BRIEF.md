# Brief for the delegate agent (state of the repo on 2026-11-26)

Read this first. It replaces anything older you were told. The facts below changed after your earlier work.

## What changed (all recorded in `docs/UPDATES.md`)
1. **Robot/world re-baselined** to the two PDFs: track 0.653 m, overall 0.954 x 0.733 m, LiDAR on the lower plate (x=0.425, +-80 deg, 160 samples), camera on the top plate (x=0.325, z=0.40), arm per guide 8.1.
2. **`DetachableJoint` plugin removed** from the URDF. It welded the rover to `payload_object` at world start. Gripper attach/detach topics (`/arm/gripper/attach`, `/arm/gripper/detach`) no longer do anything; the grasp must hold by finger friction.
3. **Wheel friction is isotropic (mu 0.8)**; in-place turning works (~65 % of commanded rate is normal skid-steer scrub).
4. **Planner replaced.** `local_planner_node.py` is now a rollout (DWA/DWB-style) planner with a world-frame obstacle memory, 10 Hz. APF is gone. Same topics. Do not edit it.
5. **`checkpoint_correction_node` now gates resets**: it accepts a QR correction only when `/pose` is within `max_gate_m` (0.5 m) of the checkpoint. Before, it teleported the estimate the moment a QR decoded from several metres away.
6. **Test harness**: `tools/validation/robust/` (`harness.py`, `common.py`, `s0_conformance.py`, `s1_navigation.py`). It uses `ROS_DOMAIN_ID=43`, `GZ_PARTITION=robust_tests`, ground truth from `/world/igvc_arena/dynamic_pose/info`, and tears the simulator down on SIGINT/SIGTERM.

## Corrections to the task list I gave you
* **Task "sim `/encoder_state` and `/imu/data` publishers": mostly exists.** `simulated_esp32_bridge.py` already publishes `/encoder_state` (39,524 CPR, noise) from `/model/igvc_rover/odometry` and `/imu/data`. Your job is to *test* them: quantization, rate (50 / 100 Hz), noise, sign conventions, and E-stop handling. Do not write new publishers unless a test proves a gap.
* **Firmware fixes**: the four firmware files already have uncommitted edits in `git status`. Review those first, then finish the remaining items and run `validate_workspace.py --strict-firmware`.
* **Localization drift test**: measure drift of `/pose` against ground truth with checkpoint correction OFF and ON. Wheel odometry from Gazebo's DiffDrive integrates commanded wheel rotation, so expect it to over-report on slip; IMU is the heading authority.

## Rules
* Safety: bound every probe with `timeout`; kill only PIDs you started (literal PIDs, never `pkill -f` / `killall`); confirm there are 0 leftover `gz sim` / `igvc_` processes before and after a run. Two sims on the same domain contaminate each other.
* Source the workspace first: `source /opt/ros/jazzy/setup.bash && source install/setup.bash`. `install/` is symlink-install.
* Do not touch: `src/igvc_planning/`, `src/igvc_description/urdf/rover.urdf.xacro`, `src/igvc_simulation/worlds/igvc_arena.sdf` physics, `tools/validation/robust/{harness,common,s0_*,s1_*}.py`. Add new suites as new files (`s2_camera.py`, `s6_estop_watchdog.py`, `loc_drift.py`) that import the harness.
* Report only what ran, with the command and the pass/fail counts. "Done means it ran" (CLAUDE.md section 6).

## Your tasks, in order
1. `loc_drift.py` — straight 10 m, 90 deg turn, slow/fast, and a slick-tile run; drift vs truth, checkpoint correction off and on.
2. Encoder/IMU data-path checks (`tools/validation/robust/data_path.py`).
3. Finish firmware items; strict validator must pass.
4. `s2_camera.py` — signs (left/right arrows, speed 30/50, stop), QR (`IGVC_CP_01`), traffic signal red/green/amber at 1-5 m and +-30 deg. Textures are the delegate-rewritten ones in `src/igvc_simulation/textures/`.
5. `s6_estop_watchdog.py` — `/cmd_vel` 500 ms timeout stops the motors; E-stop latches; resume only after clear.
6. `tools/validation/robust/README.md` and a section 8 in `docs/UPDATES.md`.
