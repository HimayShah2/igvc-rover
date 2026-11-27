# Delegate brief, round 5 (2026-11-26): sign actions, decision zone, then the encoderless estimator

Read `docs/DELEGATE_BRIEF.md` to `_4.md` first. Their rules still apply: own domain 51-54 and partition `sub_5x`, literal-PID kills only, no `pkill -f` or `killall`, bound every run with `timeout`, local commits only, end commits with `Co-Authored-By: Claude Sonnet 5.5 <noreply@anthropic.com>`.
The goal is `docs/COMPETITION_COVERAGE.md` (the union of the PoC task list and the PoC scored stages). This round closes items 8 and 11, then item 14.

## Files you may and may not edit
* May edit: `src/igvc_planning/igvc_planning/task_state_machine_node.py`, `src/igvc_perception/igvc_perception/camera_node.py`, new suite files under `tools/validation/robust/` named `s2b_*.py` and `s2c_*.py`, `docs/`, `CLAUDE.md` and `AGENTS.md` (keep the two identical).
* Do NOT edit: `src/igvc_planning/igvc_planning/local_planner_node.py` (the lead is editing it), `src/igvc_description/urdf/rover.urdf.xacro`, `lane_*.py`, `tests/test_lane_geometry.py`, `tools/validation/robust/{harness,common,s0_*,s1_*,s1b_*,s1c_*,lane_*}.py`.
* Harness note: `harness.py` hard-codes domain 43. Your suites must set `ROS_DOMAIN_ID` and `GZ_PARTITION` from `IGVC_TEST_DOMAIN` and `IGVC_GZ_PARTITION` themselves (as `s4_grasp.py` and `s5_parking.py` do). Check with `ps -eo pid,args | grep -E "gz sim|igvc_"` before and after each run. Never use domain 43.

## Facts about the current code (read, do not trust)
* Signs reach the state machine as strings on `/qr_detection` (`QRDetection.tag_id`). `qr_cb` in `task_state_machine_node.py` handles `STOP` (halt 3 s), `RED` (hold up to 5 s) and `GREEN` (resume), and in the decision zone `LEFT`/`BRANCH_A`/`1` and `RIGHT`/`BRANCH_B`/`2`. Speed-limit and turn-arrow tags are NOT acted on. AMBER is not handled. Verify each of these by reading the code and by running it.
* World objects: `stop_sign` (24.0, 1.5), `traffic_signal` (27.0, 3.0), `speed_limit_sign` (8.0, -1.2), `decision_signpost` (28.0, 4.1), `branch_divider` (31.0, 4.1), `sign_turn_left` (44.0, 2.0), `sign_turn_right` (46.0, 2.0).
* `s2_camera.py` already tests recognition only. Do not edit it.

## Task 1. Sign-action suite `tools/validation/robust/s2b_sign_actions.py` (>= 8 cases)
The rover must ACT on what the camera reads. Run the full stack (camera, state machine, planner) and drive the rover toward each sign. Measure with Gazebo ground truth, not with topics.
1. STOP sign: rover stops within 1.5 m before the sign, stays stopped >= 2.5 s, then resumes. Fail if it passes the sign without stopping.
2. Traffic signal RED: holds position while red, resumes after GREEN. AMBER: decide the rule (slow then stop), implement it, and state it in the file header.
3. Speed limit 30 and 50: after the sign, ground-truth speed must stay at or below the limit plus 10 %. The cap needs the planner, which you may not edit. Implement the state-machine side only: publish `std_msgs/Float32` on `/speed_limit` (m/s, 0 or negative = no limit) and add that topic to the table in `CLAUDE.md` and `AGENTS.md`. The lead adds the planner subscription. Until then mark these cases `BLOCKED_ON_PLANNER`, not PASS.
4. Left and right arrows: the turn happens in the right direction at the sign. Define the expected action in the file header and implement the state-machine side.
5. Negative cases: a sign seen at the wrong distance, and a flickering read, must not trigger an action. Say what you chose.
Report per case: expected, measured, PASS, FAIL or BLOCKED. Fix real bugs in the state machine and camera node, and say what you fixed.

## Task 2. Decision-zone suite `tools/validation/robust/s2c_decision_zone.py` (>= 6 cases)
1. Rover approaches `decision_signpost` (28.0, 4.1). With a LEFT tag it must take the left branch, with a RIGHT tag the right branch. Judge by ground-truth position after the `branch_divider` (31.0, 4.1), not by log lines.
2. Cases: LEFT, RIGHT, BRANCH_A, BRANCH_B, no readable tag (state the safe behaviour and implement it: stop and wait, or a documented default), a wrong or garbled tag (must not pick a branch).
3. Do it with the real camera path, not only by publishing `/qr_detection` by hand. Use one hand-published case only as a baseline and label it.
4. Make world variants the way `s1b_lane.py` does (copy the arena SDF next to the original with a `_variant_` name, delete it after). Do not edit `igvc_arena.sdf`.

## Task 3. The encoderless estimator
Do `docs/DELEGATE_BRIEF_4.md` after tasks 1 and 2 are committed.

## Before each commit and in the report
Run `python3 tools/validation/validate_workspace.py` and `python3 -m pytest tests/` (sourced). One commit per theme. Report per task: what you found, what you changed, the command, the counts. Say what could not be verified. Do not weaken a test to make it pass.
