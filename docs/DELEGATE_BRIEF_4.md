# Delegate brief, round 4 (2026-11-26): the rover has NO wheel encoders

Read `docs/DELEGATE_BRIEF.md`, `_2.md`, `_3.md` first. Their rules still apply (own domain 51-54, literal-PID kills only, no `pkill -f`, local commits only, do not edit `src/igvc_planning/` or the lane files, end commits with the Co-Authored-By line).
Round 3 is received and will be re-run by the lead before it is accepted.

## Decision from the user
Plan for a rover WITHOUT wheel encoders. Distance must come from other sources. The IMU (BNO085) stays the only heading source. Encoders may be added later, so keep the encoder path as an OPTIONAL speed source.

## Design (lead's decision, implement this)
Speed estimate `v_est` (m/s, forward) is fused from three sources:
1. **Motor model (feed-forward).** `v_model = k_v * duty * V_batt` per side, averaged. `k_v` is a parameter to be calibrated once on the floor (default from the sim). `duty` is the commanded duty, `V_batt` comes from the BMS voltage topic (add `/battery_voltage` `std_msgs/Float32`; the sim publishes a constant 12.0 V with an optional sag parameter).
2. **Camera ground speed (correction).** New node `visual_odometry_node.py` in `igvc_perception`. It takes `/camera/image_raw`, builds the same bird's-eye view as `lane_geometry.GroundProjector.make_bev` (camera height 0.40 m, pitch 0.08 rad, hfov 1.48), and runs `cv2.phaseCorrelate` between consecutive bird's-eye frames. The shift in metres divided by dt gives forward and sideways speed. Output `/vo_speed` (`geometry_msgs/Vector3Stamped`: x forward m/s, y lateral m/s, z quality 0..1). Quality = phase-correlation response; below a threshold publish quality 0 and the estimator ignores it. No depth is needed: the floor is a known plane.
3. **IMU (stand-still and slope).** When |gyro| and the high-pass-filtered |accel| are below thresholds for 0.3 s, force `v_est = 0` (zero-velocity update). Use IMU pitch to turn horizontal distance into ground distance on ramps (distance = horizontal / cos(pitch)), and publish pitch to `/slope` if useful.
Fusion: complementary filter, `v_est = v_model + g * (v_vo - v_model)` with `g` scaled by the quality; log both raw values.

`pose_estimator_node` gets a parameter `speed_source` (`encoders` | `fused`, default `fused`). In `fused` mode `/encoder_state` is not needed. Keep `encoders` mode working. Heading, checkpoint reset and `test_mode` stay as they are. Keep `/pose`, `/odometry/filtered_own` and all other topics. Update the topic table in `CLAUDE.md` and `AGENTS.md` (keep them identical).

## Tests (in order)
1. **Unit tests** (`tests/`): the fusion filter and the phase-correlation speed on synthetic shifted textures (known shift, noise, no texture).
2. **`loc_drift.py` with encoders removed** (`speed_source:=fused`, simulator `/encoder_state` publisher off or ignored): report straight 10 m, 90 deg turn, slow, fast, slick tile. Compare to the encoder numbers (straight_10m 0.028 m).
3. **Floor texture matters.** The default sim floor is easy. Run the straight and turn cases on (a) the default floor, (b) a plain uniform floor with no texture (worst case), (c) the dark carpet colour. State plainly which cases fall back to the motor model only and the resulting error. Do not tune to hide a failure.
4. **Ramp case:** drive up the ramp in the arena; report the distance error with and without the pitch correction.
5. **Dependency check:** list every node that reads `/encoder_state` (slip detector, s6, others) and what it does without it. Do not silently change their behaviour; report.

## Report
Per item: what you found, what you changed, the command, the counts. Say which findings could not be verified.
