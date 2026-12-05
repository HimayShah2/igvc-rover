# Delegate brief, round 3 (2026-11-26)

Read `docs/DELEGATE_BRIEF.md` and `docs/DELEGATE_BRIEF_2.md` first. Their rules still apply. Round 2 is accepted: `pytest tests/` gave 28 passed, and the lead agent re-ran `s1_navigation.py` with your sim-noise changes: 12/12.

## Rules (short form)
* Source the workspace: `source /opt/ros/jazzy/setup.bash && source install/setup.bash`.
* Bound every probe with `timeout`. Kill only PIDs you started, by literal PID. Never use `pkill -f` or `killall`.
* Before and after each sim run, confirm 0 leftover `gz sim` / `igvc_` processes. Use your own `ROS_DOMAIN_ID` (51-54) and `GZ_PARTITION`. The lead agent uses domain 43. Do not use it.
* Do not edit: `src/igvc_planning/`, `src/igvc_description/urdf/rover.urdf.xacro`, `src/igvc_perception/igvc_perception/lane_*.py`, `tests/test_lane_geometry.py`, `tools/validation/robust/{harness,common,s0_*,s1_*,s1b_*,lane_*}.py`. The lead agent is editing the planner and the lane estimator now.
* Do not push to GitHub. Local commits only, one per theme. End each message with: `Co-Authored-By: Claude Sonnet 5.5 <noreply@anthropic.com>`.
* Report only what ran: the command and the pass/fail counts. Say which findings were wrong or could not be verified.
* If a suite needs a teleport, use the current `harness.py`. It passes `test_mode:=true` to the pose estimator.

## Task 1. S4 grasp stage (highest priority)
Write `tools/validation/robust/s4_grasp.py` in the style of `s1_navigation.py` (look at it, do not edit it).
1. Cases (at least 6): payload at the nominal position; payload offset left, right, closer, farther; payload at the edge of reach. Add one case where the payload is out of reach. The expected result there is a clean refusal, not a collision.
2. Per case, check: the arm reaches the pre-grasp pose, the gripper closes, the payload lifts by a minimum height, the arm returns to the stow pose, and no joint leaves its limit. Check the stow height against the rule limit in `docs/SPEC_CONFLICTS.md`.
3. Use `arm_ik_solver_node` and `arm_manipulator_node`. Fix real bugs in the arm nodes. Say what you fixed.
4. Payload size, payload mass and the servo model are open spec decisions. Read them from one parameter file (`tools/validation/robust/s4_params.yaml`), with the current URDF/world values as defaults. Do not hard-code them in the test.
5. Run it. Report the counts per case.

## Task 2. S5 parking stage
Write `tools/validation/robust/s5_parking.py`.
1. Cases (at least 6): approach the parking zone from different start poses (straight, 20 deg yaw, 0.3 m lateral, reversed start, from the ramp side, with a cone in the way).
2. Per case, check: the rover stops inside the zone, the final position and heading error are below limits you state in the file header, and the footprint never comes within the safety margin of a pylon.
3. You drive the existing planner with `/target_waypoint`. You do not edit it. If the planner fails a case, report the case and the trace. Do not tune the planner.
4. Run it. Report the counts per case.

## Task 3. Re-run the other suites on the new sim noise
1. Run `loc_drift.py`, `s0_conformance.py`, `s2_camera.py` and `s6_estop_watchdog.py` once with `enable_realistic_noise` off and once with it on (`wheel_scale_factor:=1.02`, `slick_slip_gain:=0.25`).
2. Report one table: suite, noise off, noise on, counts. Include the drift numbers from `loc_drift.py`.
3. Any case that fails only with noise on is a finding. Do not weaken the test to make it pass. Say what the cause is.

## Task 4 (only if tasks 1 to 3 are done). Odometry with covariances
1. `pose_estimator_node` should also publish `nav_msgs/Odometry` on `/odometry/filtered_own` with pose and twist covariances. Keep all existing topics and behaviour. The topic table in `CLAUDE.md` and `AGENTS.md` (keep them identical) lists the new topic.
2. Verify the message with `ros2 interface show nav_msgs/msg/Odometry` and `ros2 topic echo --once`.
3. Do not add `robot_localization`. This only prepares for it.

## Order and report
Do the tasks in the order 1, 2, 3, 4. Run `python3 tools/validation/validate_workspace.py` and `pytest tests/` before each commit. Report per task: what you found, what you changed, the command you ran, and the counts.
