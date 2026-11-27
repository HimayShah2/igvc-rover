# Competition coverage checklist (PoC task list + PoC scored stages)

Target (set by the user): the rover must do the UNION of both lists below. Bonus (RL navigation) is out of scope for now.
Status column: PASS = ran and passed in simulation, PARTIAL = some cases pass while others fail or are untested, FAIL = ran and failed, GAP = not tested or code not validated.
Last updated 2026-11-27.

All results are simulation only (headless Gazebo); nothing has run on the RPi 5 or hardware.

## Requirements (union)

| # | Requirement (source) | Test / evidence | Status | Next action | Owner |
|---|---|---|---|---|---|
| 1 | Move autonomously a set distance or time, stop accurately (PoC 1, Stage 1) | S1 straight cases | PASS (S1 straight, 4 variants, within S1 11/12) | Add timed-run case | lead |
| 2 | Follow a path for 3 minutes with simple left and right turns (Stage 1) | S1c lane course (mixed, S-bend, U-turn) | PARTIAL (S1 left-turn leg passes; 3-minute continuous path following not tested) | Add 3-minute continuous path-following run; finish S1c | lead |
| 3 | Ramp, uneven surface, no manual help (PoC 2, Stage 3) | S1 ramp and rough-patch cases | PASS (S1 ramp up/down and rough patch, within S1 11/12) | Decide ramp angle to test (rulebook mentions 40 deg) | lead + mech |
| 4 | Underpass, tunnel, narrow bridge (Stage 3) | S1 bridge and tunnel cases | PARTIAL (tunnel PASS; narrow bridge passes alone and after previous case, failed once in full suite on 90 s timeout from carried-over planner obstacle memory; underpass GAP) | Resolve underpass clearance in `docs/SPEC_CONFLICTS.md` and add underpass case; investigate carried-over planner obstacle memory behind the bridge failure | lead |
| 5 | Detect a stationary obstacle, avoid it, resume the original path (PoC 3, Stage 2) | S1 cones and barrels | PARTIAL (avoidance PASS; return-to-line and cone-in-lane not tested) | Add return-to-line metric and a cone-in-lane case | lead |
| 6 | Do not cross the arena boundary while detouring (Stage 2) | none | GAP (not tested) | Add boundary-keeping check (planner and test) | lead |
| 7 | Recognise stop, left, right, speed limit, traffic signal (PoC 4) | `s2_camera.py` 23/23 | PASS (23/23 earlier; not rerun 2026-11-27) | none | - |
| 8 | Execute the matching action (stop, turn, slow, wait at red) (PoC 4) | `s2b_sign_actions.py` 9/9 | PASS (9/9: stop, red/green, amber, speed limit 30 and 50, arrow left and right, two negative cases) | none | agent |
| 9 | Detect a parking zone, park inside it, stop (PoC 5) | `s5_parking.py` | PARTIAL (S5 4/6; reversed start and cone-in-way end 60 and 66 deg off bay axis (limit 15); stall about 0.25 m from bay centre) | Fix planner for reversed start and cone-in-way end; fix stall about 0.25 m from bay centre | lead |
| 10 | Grasp an object en route (Stage 3) | `s4_grasp.py` | PARTIAL (S4 5/7; both failures are the stow-height spec conflict, 0.615-0.645 m vs 0.527 m limit) | Resolve stow-height conflict (fix stow pose); add grasp-during-course case (not tested) | lead + mech |
| 11 | Smart decision zone: read QR, AR code or sign, choose the correct route (Stage 4) | `s2c_decision_zone.py` 7/7 | PASS (S2c 7/7 on rerun) | Full-mission branch selection not tested (see row 15) | agent |
| 12 | Dynamic obstacle: stop, wait, resume (Stage 5) | `s3_dynamic.py` 2/8 | FAIL (2/8: same direction ahead and parked in lane pass) | Fast, head-on and close-to-start patrols probably not solvable by waiting alone; slow crossing flaky (passed in three runs, failed last full run) | lead or agent |
| 13 | Safety: E-stop and 500 ms watchdog | `s6_estop_watchdog.py` | PASS (4/4) | none | lead |
| 14 | No wheel encoders: distance from motor model, camera ground speed, IMU | `docs/DELEGATE_BRIEF_4.md` | GAP (code and 8 unit tests exist, uncommitted; not validated in simulation; default speed_source is still encoders) | Validate encoder-less speed estimate in simulation before changing speed_source | agent |
| 15 | Whole run end to end through the state machine | none | GAP (full mission not tested) | Full-mission test after the above | lead |

## Name mapping (competition stage to test suite)
Stage 1 basic navigation: S1 straight/turn + S1c. Stage 2 obstacle avoidance: S1 cone/barrel cases. Stage 3 terrain and grasp: S1 ramp/bridge/tunnel/rough + S4.
Stage 4 decision zone: S2 camera + S2b sign actions + S2c decision zone. Stage 5 dynamic obstacle: S3 (2/8).
