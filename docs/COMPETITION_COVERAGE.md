# Competition coverage checklist (PoC task list + PoC scored stages)

Target (set by the user): the rover must do the UNION of both lists below. Bonus (RL navigation) is out of scope for now.
Status column: PASS = ran and passed in this repo, REPORTED = passed per the delegate and not yet re-run by the lead, GAP = no test or failing.
Last updated 2026-11-26.

## Requirements (union)

| # | Requirement (source) | Test / evidence | Status | Next action | Owner |
|---|---|---|---|---|---|
| 1 | Move autonomously a set distance or time, stop accurately (PoC 1, Stage 1) | S1 straight cases | PASS before planner patch, re-run pending | Re-run S1 twice after the stall-detector patch; add timed-run case | lead |
| 2 | Follow a path for 3 minutes with simple left and right turns (Stage 1) | S1c lane course (mixed, S-bend, U-turn) | camera off: PASS 0.35 m; camera on and colour variants pending | Finish S1c; add a 3-minute continuous run | lead |
| 3 | Ramp, uneven surface, no manual help (PoC 2, Stage 3) | S1 ramp and rough-patch cases | PASS (sim ramp 12 deg; rocker-bogie fixed in sim) | Decide ramp angle to test (rulebook mentions 40 deg) | lead + mech |
| 4 | Underpass, tunnel, narrow bridge (Stage 3) | S1 bridge and tunnel cases | tunnel and bridge PASS; underpass GAP | Resolve underpass clearance in `docs/SPEC_CONFLICTS.md`, add case | lead |
| 5 | Detect a stationary obstacle, avoid it, resume the original path (PoC 3, Stage 2) | S1 cones and barrels | PASS for avoidance; GAP for explicit return-to-line and cone-in-lane | Add return-to-line metric and a cone-in-lane case | lead |
| 6 | Do not cross the arena boundary while detouring (Stage 2) | none | GAP | Add boundary-keeping check (planner and test) | lead |
| 7 | Recognise stop, left, right, speed limit, traffic signal (PoC 4) | `s2_camera.py` 23/23 | PASS (quiet machine) | none | - |
| 8 | Execute the matching action (stop, turn, slow, wait at red) (PoC 4) | none | GAP | Closed-loop sign-action suite through the state machine | agent |
| 9 | Detect a parking zone, park inside it, stop (PoC 5) | `s5_parking.py` | REPORTED 4/6 (reversed start and cone-in-way fail) | Re-run, then fix or report planner cases | lead |
| 10 | Grasp an object en route (Stage 3) | `s4_grasp.py` | REPORTED 7/7 (rover stationary); stow height 0.615 m vs 0.527 m limit | Re-run; add grasp-during-course case; fix stow pose | lead + mech |
| 11 | Smart decision zone: read QR, AR code or sign, choose the correct route (Stage 4) | camera reads QR and signs | GAP for branch selection end to end | Decision-zone suite | agent |
| 12 | Dynamic obstacle: stop, wait, resume (Stage 5) | none | GAP | S3 suite (>= 6 cases) | lead or agent |
| 13 | Safety: E-stop and 500 ms watchdog | `s6_estop_watchdog.py` | REPORTED 4/4 | Re-run | lead |
| 14 | No wheel encoders: distance from motor model, camera ground speed, IMU | `docs/DELEGATE_BRIEF_4.md` | GAP (not built) | Hand brief 4 to the delegate | agent |
| 15 | Whole run end to end through the state machine | none | GAP | Full-mission test after the above | lead |

## Name mapping (competition stage to test suite)
Stage 1 basic navigation: S1 straight/turn + S1c. Stage 2 obstacle avoidance: S1 cone/barrel cases. Stage 3 terrain and grasp: S1 ramp/bridge/tunnel/rough + S4.
Stage 4 decision zone: S2 camera + new decision-zone suite. Stage 5 dynamic obstacle: S3 (not built).
