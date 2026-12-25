# Real-Rover Tuning Guide (sim → real)

Written 2026-12-05, audited against the code 2026-12-06 (nothing here was run on the real rover). This guide lists what you must measure and set on the REAL rover, because the simulation guessed these
values. Do the steps IN ORDER: each step needs the steps before it.

Every value below gives its file and its parameter. After each step, write the measured value in the "Record" table at the end.

> Rule: measure, do not guess. If you cannot measure a value, keep the default and mark it UNMEASURED in the Record table.

---

## 0. Before you start

| Need | Why |
|---|---|
| A flat floor, at least 8 m straight + 3 m wide | straight-run and turn tests |
| A measuring tape (at least 10 m), masking tape for marks | true distances |
| A protractor or a phone compass app | heading checks (rough only) |
| A multimeter | battery divider, servo rail, grip-current sensor |
| The E-stop switch fitted (NC, pin 30 to GND) | with no switch, the Mega stays in E-stop (`config.h`). On the bench only, jumper pin 30 to GND |
| Wheels off the ground (blocks under the chassis) | first motor tests |

Bring up the real stack:
```bash
cd ~/igvc-rover-master && source /opt/ros/jazzy/setup.bash && source install/setup.bash
```
```bash
ros2 launch igvc_bringup rover_bringup.launch.py
```

---

## 1. Geometry (single source: `src/igvc_description/config/robot_geometry.yaml`)

Measure the real rover with the tape. Edit the yaml, then regenerate the firmware header:
```bash
python3 tools/geometry/gen_firmware_geometry.py
```

| Value | Now (ASSUMED) | How to measure |
|---|---|---|
| `wheel_radius` | 0.09 m | Measure the wheel diameter and divide by 2. Better: roll the wheel 1 turn on the floor, then radius = distance / 2π |
| `track_width` | 0.63 m | Left wheel centre to right wheel centre |
| `wheelbase` | 0.80 m | Front axle to rear axle |
| `footprint_length` / `footprint_width` | 0.98 / 0.71 m | The overall outer size, WITH anything that sticks out (arm in stow pose, bumpers, cables). The planner uses this for every collision check |
| `lidar_x`, `lidar_z` | 0.28 / 0.30 m | LiDAR centre ahead of / above `base_link`. In the URDF `base_link` is the point on the ground between the wheels (the wheel joints sit `wheel_radius` above it; `base_footprint` is at the same place). Frames follow REP 103: +x forward, +y left, +z up, +yaw counter-clockwise |
| `camera_x`, `camera_z`, `camera_pitch` | 0.24 m / 0.40 m / 0.0 rad | Camera lens position, and the nose-down angle. The pitch default is 0.0 (level, since 2026-12-08) because with the down camera the top camera reads signs, lights and QR only and a level view keeps raised signs in view. With ONE camera that also does the lane, set `camera_pitch` 0.08 again. **Critical for lane detection when this camera does the lane**: a 0.02 rad pitch error moves the tape about 0.1 m at 2 m range. Measure the real tilt with a phone level (`tools/calibration/camera_mount.py` also gives it, section 9) |
| `imu_x/y/z` | 0, 0, 0.20 | BNO085 position |
| `arm_base_x`, `arm_base_z` | 0.275 / 0.35 m | Arm base position (the deck top) |
| Arm link lengths | 0.15 / 0.14 / 0.08 m | Measure the real extrusion-rod links (the arm is 3-DOF: waist, shoulder, elbow + gripper) |

Pass: the URDF in RViz matches the real rover from the side and from the top.

---

## 2. Battery voltage divider (Mega frame 0x03 → `/battery_voltage`)

The motor model scales the speed by battery voltage, so this must be right first.

1. Measure the two divider resistors, or measure the input voltage and the A1 pin voltage with the multimeter.
2. Set `BATTERY_DIVIDER_RATIO` = V_battery / V_pin in `firmware/mega_controller/include/config.h` (now 4.0, a placeholder). Flash the Mega.
3. Check:
   ```bash
   ros2 topic echo /battery_voltage --once
   ```
   It must be within 0.1 V of the multimeter.
4. Only then set `use_battery_voltage: true` for `pose_estimator_node` (rover_bringup keeps it off until this is done).

---

## 3. Motors (wheels off the ground first, then on the floor)

### 3a. Direction and wiring
Command a slow forward speed, wheels in the air:
```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"
```
All 6 wheels must turn forward. Then use `angular: {z: 0.5}`: the rover must turn LEFT (counter-clockwise from above, REP 103).
If one side is wrong, swap that side's motor leads or flip the side in firmware. Stop with Ctrl-C: the Mega watchdog stops
the motors 500 ms after the last command. Check that it does.

### 3b. Static friction deadband — `MOTOR_MIN_DUTY` (`config.h`, now 0.0 = off, UNMEASURED)
On the floor, raise the duty from 0 in small steps until the rover JUST creeps. Set that duty as `MOTOR_MIN_DUTY`.
Without it, small speed commands do nothing, and the planner's slow manoeuvres (parking, the grasp approach) stall.

### 3c. Motor model — `motor_calibration.py` (floor, real stack running)
The rover has NO wheel encoders. Its speed estimate comes from the flow sensor + IMU, with a MOTOR MODEL as a backup.
The model is in `pose_estimator_node` (`speed_fusion.py`, `flow_imu_fusion.py`):

Note: on the real rover `/vo_speed` (the flow sensor) exists ONLY when `serial_bridge_node` runs with `enable_flow_vo: true` (default `false`; `rover_params.yaml` does not set it, and `rover_bringup.launch.py` does not either). Until then `speed_source:=flow` (the default) runs on the motor model + IMU only. The sensor axis signs, baud and level shifter are UNVERIFIED bench items. Nothing here ran on a real sensor.

  v_model = motor_gain × v_cmd × (V_batt / nominal_voltage) / (1 + motor_turn_k × |w_cmd|),  with lag motor_tau

| Parameter | Now | Test |
|---|---|---|
| `motor_gain` (k) | 1.0 | `straight`: speed you measured with the tape / commanded speed |
| `motor_tau` | 0.25 s | `step`: time to 63 % of the final yaw rate |
| `motor_turn_k` | 0.0 | the speed lost in a turn: drive an arc at known v, w and measure |
| `nominal_voltage` | 12.0 V | keep it, or set it to the battery voltage during the test |

```bash
python3 tools/calibration/motor_calibration.py --confirm straight --speeds 0.1 0.2 0.3 --duration 4
```
```bash
python3 tools/calibration/motor_calibration.py --confirm step --w 0.8
```
```bash
python3 tools/calibration/motor_calibration.py --confirm spin --w 0.8 --duration 4
```
The rover MOVES: keep a hand on the E-stop. The limits are 0.3 m/s, 1.5 rad/s and 5 s. Do each test 3 times and use the median.

Also check from the `straight` table:
- the mean |yaw rate| must be near 0. If it is not, one side is stronger; trim it in firmware.
- the speed at 100 % duty must be near `V_FULL_DUTY_M_S` = 0.74 m/s (firmware; 60 RPM × r 0.09 × `MOTOR_SPEED_GAIN` 1.31). The planner's `max_v` (0.6 m/s) must
  stay BELOW the real top speed, so the controller keeps some headroom.

### 3d. Acceleration
`MOTOR_ACCEL_SLEW_PER_S` 1.0 (0 to full in 1.0 s) and `MOTOR_DECEL_SLEW_PER_S` 2.0 (full to 0 in 0.5 s) (`config.h`). If the rover jerks, tips the arm, or the wheels slip at a start,
lower it. The planner assumes it can brake at 1.2 m/s² (`max_decel` in `local_planner_node.py`, not overridden in `rover_params.yaml`; `CLAUDE.md` 4.C): a real stopping distance longer than the planner thinks causes
contacts. Measure the stopping distance from 0.6 m/s with the E-stop and with a zero `/cmd_vel`.

---

## 4. IMU (BNO085) — the ONLY heading source

1. Mount it flat and rigid, away from the motors and the battery cables (magnetic noise).
2. Run the BNO085 calibration routine (move it in a figure 8, then on each axis) until the accuracy flags are high.
3. Gravity check, on a level floor, rover still:
   ```bash
   python3 .agents/skills/ros2-troubleshooting/scripts/check_imu_gravity.py --topic /imu/data
   ```
   Pass = +9.81 on +Z after TF.
4. Heading check: turn the rover by hand exactly 90° (tape on the floor) 4 times. The yaw must change by 90° ± 2° each time
   and return to the start within ± 3°.
5. Drift check: leave the rover still for 5 min, motors ON (PWM noise). The yaw drift must be < 1°.
6. If the magnetic environment is bad (drift or jumps near steel), try `IMU_USE_GAME_ROTATION_VECTOR 1` (`config.h`): it
   has no magnetometer, so it does not jump, but it drifts slowly.
7. `flow_accel_has_gravity` (`pose_estimator_node`, now True, UNVERIFIED): set it to match what the firmware sends
   (the raw accelerometer = True, or linear acceleration = False). If it is wrong, the speed filter predicts ±9.8 m/s² on slopes.

---

## 5. Optical flow sensor (MTF-02P on Mega Serial1, MicoLink)

1. Wiring: sensor TX → level shifter → Mega RX1 (pin 19). 115200 baud (from a reseller page: check the TX with a scope).
2. Mount it looking straight down, at its rated height range, with a clean lens. Check `/vo_speed`:
   ```bash
   ros2 topic hz /vo_speed
   ```
   ```bash
   ros2 topic echo /vo_speed --once
   ```
   Push the rover forward by hand: `x` must be POSITIVE. Push it left: `y` must be positive. `z` (quality) must be > 0.3 on
   the competition surface. Test on grass, on concrete, and in shade.
3. Scale — `flow_scale_init` (`pose_estimator_node`, now 1.0):
   ```bash
   python3 tools/validation/robust/flow_calib.py real --distance 6.0
   ```
   Do it 3 times on the real surface. Put the median in `rover_params.yaml` under `pose_estimator_node`. A 2 % scale error is
   2 m over a 100 m course.
4. `flow_q_min` (0.3) and `flow_sigma` (0.03 m/s): raise `flow_q_min` if the speed jumps on a surface with low texture.

---

## 6. Skid-steer side slip — `icr_x` (`pose_estimator_node`, now 0.04 m from Gazebo)

Drive a full circle of known radius (tape a 2 m radius circle) at 0.3 m/s. Compare the end pose with the start. Tune `icr_x`
(range 0 to 0.15) until the circle closes. The effect is small (≤ 2 × icr_x), so do this after steps 3–5.

---

## 7. Dead-reckoning check (the result of steps 2–6)

Drive a 20 m closed loop (a rectangle with tape marks). Pass: the position error at the end is < 0.4 m (2 %), and the heading
error is < 3°. If it fails: first the flow scale (5), then the IMU heading (4), then `icr_x` (6).

---

## 8. LiDAR (RPLiDAR on `/dev/ttyRPLIDAR`, 460800 baud for C1/R2)

1. Check that the udev alias exists (`tools/99-igvc-rover.rules`, `tools/setup_udev_rules.sh`). Port names like
   ttyUSB0/ttyACM0 change between boots.
2. Orientation: put a box 1 m straight ahead, then 1 m to the left. In RViz, `/scan` must show it ahead, then left.
   If it is mirrored or rotated, fix the mount yaw in the URDF or `inverted` in `rover_params.yaml`.
3. Self-hits: with nothing near, no points may appear inside the footprint. Raise `lidar_self_margin` if the wheels or rods
   show up.
4. `scan_fov_deg` / `min_angle_deg` / `max_angle_deg` (`scan_fov_deg` 200 in `rover_params.yaml`; the mounted LiDAR sees 230° from `lidar_fov_deg`; `min_angle_deg` / `max_angle_deg` are not used while `scan_fov_deg` is below 359): set them to what the mount really sees (the arm
   and the chassis may block parts).
5. Cones: check that a real traffic cone is seen at 3 m (thin legs or a black cone can return few points).

---

## 9. Camera and lane detection

1. Intrinsics and mount: calibrate each real camera with the repo tools `tools/calibration/camera_intrinsics.py` and `camera_mount.py`
   (checkerboard `docs/bringup/checkerboard_9x6_25mm.pdf`; procedure in [BRINGUP_GUIDE.md](bringup/BRINGUP_GUIDE.md) section (k2), or the Calibration tab
   of the tuning GUI). Paste the printed values into `robot_geometry.yaml` (`camera_hfov`, `camera_focal_px`, now ASSUMED 78° diagonal) and set
   `intrinsics_file` / `down_intrinsics_file` of `lane_estimator_node` (empty = off). The tools were tested on synthetic images and in the simulator only.
2. Pose: set `camera_x/z/pitch` from step 1. Check it: put 2 tape strips 1.76 m apart, rover centred. `/lane_offset_v2`
   must read x ≈ 0. Move the rover 0.3 m left: x must read about +0.3 m (± 0.05).
3. View window: in the sim, with the one-camera pitch 0.08 rad, the camera sees the ground from 1.15 m to 2.41 m ahead (the default pitch is 0.0 now; the window then starts farther out). On a R 1.5 m bend, the inner tape is
   NEVER in view (PHYSICAL LIMIT, 2026-12-05). Measure the real window: lay tape across the lane at 1.0, 1.5, 2.0 and 2.5 m
   and see which ones the estimator uses. A lower pitch sees nearer, a higher pitch sees further; do not change the pitch
   without redoing step 2.
4. Real tape and ground: record 1 minute of `/camera/image_raw` on the real surface (sun, shade, wet grass):
   ```bash
   ros2 bag record /camera/image_raw /pose /imu/data -o lane_real
   ```
   Replay it through the estimator offline. Pass: confidence ≥ 0.5 on straights, a lane width learned within 10 % of the
   real one.
5. Lane width: if the real course width is known, set `assumed_width` (`lane_estimator_node`, now 0 = learn). This makes the
   detector refuse a wrong-width pair at once (for example the gap between two rows).
6. Exposure: fix the exposure and white balance, if the camera allows it. Auto-exposure changes the colours that the
   detector uses between sun and shade.

### 9a. One camera or two (`down_camera`)

* `down_camera:=true` (`simulation.launch.py` default; `rover_bringup.launch.py` and `sensors.launch.py` default `false`): a second USB webcam looks at the ground ahead of the nose
  (`/camera_down/image_raw`, driver `v4l2_camera`, device `down_camera_device`, default `/dev/video_down`). The lane code is OFF by default (`lane_enabled` false; owner 2026-12-24: the bottom camera is not used for lanes now). With `lane_enabled:=true` the bottom camera does the lane and the tape map. The top camera does signs, traffic lights and QR.
* `down_camera:=false` (rover default): the top camera does signs, traffic lights and QR (and the lane only with `lane_enabled:=true`). Then set `camera_pitch` in `robot_geometry.yaml` back to 0.08 rad (the default is 0.0, level, for the two-camera
  split) and redo steps 2 and 3, because the lane estimator reads `cam_pitch` from that file. The planner flag `tape_view_down` and the lane estimator flag `down_camera` must agree; the launch files set both.
* The Down camera tab of the tuning GUI shows `/camera_down/image_raw/compressed` (or the raw image) with the lane centre line drawn from the down-camera geometry. It has no detector boxes: the down camera runs no sign detector.
* Decision zone (block 1 and 3, `src/igvc_planning/igvc_planning/decision_zone.py`): the priority is QR code, then AprilTag (`igvc_perception/tag_detect.py`, OpenCV `cv2.aruco`, DICT_APRILTAG_36h11), then the sign board. Each source needs its own confirmation, and a lower-priority decision waits a short grace period for a higher-priority source. Gazebo test: `tools/validation/robust/block3_decision_sim.py`.
* Start-of-run camera calibration (block 1, `igvc_perception/camera_calib.py` and `camera_exposure_calib.py`): the gain and white balance are set from a card reference at the start of a run, then corrected within bounds per frame. `lock_camera` (default `true` in `rover_bringup.launch.py`) then freezes the v4l2 auto exposure and white balance.
* Moving obstacles (block 2 and 2b): `igvc_planning/crossing_wait.py` holds the rover before a mover's band and dashes after it has passed. `mover_driver` (`igvc_simulation`, simulator only) moves the Gazebo movers. Gazebo test: `tools/validation/robust/block2b_bench.py`.
* Not verified on real cameras: the real-rover launch path for the down camera was never run (the `v4l2_camera` package was not installed on the development PC), and the two-webcam udev aliases are not written.

### 9b. Sign and light detector (`camera_node`, `sign_detect.py`)

What it does: finds STOP signs, speed-limit signs (20 / 30 / 50) and traffic-light lamps with OpenCV only, in two stages. Stage 1 finds candidate boxes on a half-scale copy
(`sign_stage1_scale`). Stage 2 checks each box at full resolution: shape (octagon for STOP, ring for speed signs, lit lens in a dark housing for lights), then physical gates
(real size gives the range, the box height gives the height above the ground). A per-sign tracker keeps a detection for `sign_track_expire` frames; QR codes are searched in candidate boxes too.
The annotated image (`/camera/image_annotated`, JPEG copy `/camera/image_annotated/compressed`) draws accepted boxes, and rejected ones when `sign_annotate_rejects` is true. That is how you see why a sign was refused.

How to tune on real signs (nothing below ran on a real sign; the gates were fitted to the simulator and to photo sets, see "Evidence"):
1. Put the real signs and a traffic light at the real height. Measure the real sizes and set `stop_size_m`, `speed_size_m`, `light_lens_m`. Set `camera_z` and `camera_pitch` from the calibration (the height gate uses them).
2. Open the Camera tab. A STOP sign at 2 to 6 m must get a box. If not, look at the rejected boxes: `sign_red_min_val` (red mask brightness floor; real signs in shade need a lower value, the simulator face renders at V about 52), `stop_min_score`, `stop_min_solidity`, `stop_min_red_fill`.
3. False STOP on a red object: raise `stop_min_score` or `stop_min_white` (letters), or check `sign_red_ground_cut_m` (red below the nearest visible ground row is ignored).
4. Traffic light: a lit lamp must pass the lens gates: `light_min_sat`, `light_min_val`, `light_lens_min_v` (absolute brightness), `light_min_fill` (lit share of the lens), `light_min_contrast` (lens against housing) and the housing gates `light_housing_dark_v`, `light_housing_dark_frac`, `light_max_cross`. A dim red STOP face read as a lamp was a false RED in the simulated tunnel (regression test `tests/test_sign_fixes.py`, map 1 tunnel frames); these gates fixed it in the simulator. Real lamps in sun may need lower `light_min_contrast`.
5. After a RED / AMBER hold ends by its time limit (`signal_hold_max_s`) without GREEN, `task_state_machine_node` ignores further RED / AMBER reads for `red_reread_block_s` (20 s, 0 = off), so one false lamp cannot latch the hold again and again.
6. STOP is acted on after the sign has left the view. The node remembers the last confirmed STOP read that was still out of range and halts when the range left (last read minus the distance driven) is inside `max_stop_dist_m`. The time limit for this is `stop_extrapolate_s` (8 s) PLUS (last read range - `max_stop_dist_m`) / 0.2 m/s, so it grows with the range still to drive. The memory is dropped when the rover has driven more than 1 m past the read range. A sign far to the side leaves the camera view several metres before the rover is inside `max_stop_dist_m`.
7. Every parameter above is in the Signs & state machine tab (`camera_node`), with its own help text. `camera_node` builds the detector settings from the live parameters on every frame, so the `sign_*`, `stop_*`, `speed_*`, `ring_*` and `light_*` rows act at once (check the restart flag of each row in the GUI).

Evidence: unit tests (`tests/test_sign_detect.py`, `tests/test_sign_fixes.py`, regression frames from PoC maps 1 to 6); real road-sign photos (GTSRB / GTSDB) through `python3 tools/validation/signs/eval_datasets.py` (the photos are not in the repo; set `--root`). Photos of road signs are not our signs: a pass there is a sanity check, not a field test.

### 9c. Camera calibration

See step 1 above and BRINGUP_GUIDE section (k2). Order: intrinsics, then mount, then paste into `robot_geometry.yaml`, then set the `intrinsics_file` parameters.

---

## 10. Arm and gripper (3-DOF + gripper, RKI-1248 servos, 6–7.4 V rail)

1. Servo zero: command 0 rad on each joint. Measure the real angle with a protractor. Correct the horn position, or add an
   offset in firmware.
2. Direction: a positive command must move each joint the way the URDF says.
3. Limits: drive each joint slowly to its limit (`arm_*_min` / `arm_*_max` in `robot_geometry.yaml`). The arm must not hit the deck, the camera or the LiDAR.
4. Stow pose (`arm_stow_deg`): check it from the camera. The arm and the closed gripper must be OUT of the camera view.
5. Grip current: `grip_sensor_v_per_a` (`robot_geometry.yaml`, 0.185 V/A ACS712-05B, zero offset measured at boot; UNVERIFIED for the real sensor). Measure the current with nothing in
   the gripper, and with the payload gripped. Set `grip_min_current_a` (`task_state_machine_node`, now 0.30 A) halfway
   between the two.
6. Servo rail: measure the voltage under load (all arm servos moving: the 3-DOF arm + gripper uses 4 of the 5 bought). It must stay ≥ 6.0 V.

---

## 11. Planner limits (`local_planner_node`)

| Parameter | Now | Set from |
|---|---|---|
| `max_v` | 0.6 m/s | below the real top speed (step 3c) |
| `max_w` | 1.4 rad/s | the real spin test (step 3c) |
| `safety_margin` | 0.07 m | raise it if the real localization error (step 7) is large |
| `max_decel` | 1.2 m/s² (default in `local_planner_node.py`) | the real stopping distance (step 3d) |
| `tape_only_cap_m` / `lane_soft_cap_m` | 0.8 / 0.25 | keep them (user decision 2026-12-04: soft pass) |

Note: `rover_params.yaml` still holds the RETIRED APF parameters (`apf_*`), and `max_linear_speed` 1.5 m/s /
`max_angular_speed` 1.2 rad/s. The rollout planner does not read them. Do not tune them; they should be removed.

### 11a. Speed caps (`local_planner_node`)

| Parameter | Default | What it limits | How to set it |
|---|---|---|---|
| `max_lat_accel` | 0.25 m/s² | Every arc: speed x turn rate must stay below it. Bend radius R allows at most sqrt(`max_lat_accel` x R) m/s. 0 = off. | Drive a marked bend of known radius at rising `/speed_limit`. Note the speed v where the body runs wide or the camera loses the tape. Set `max_lat_accel` to about v² / R at 80 percent of that speed. The 0.25 value comes from the simulator: 0.42 m/s² (v 0.6, w 0.7) left the lane in the first bend of PoC maps 2 and 4. The real rover's grip and camera are not measured. |
| `turn_cap_w_free`, `turn_cap_v` | 0.9 rad/s, 0.2 m/s | An arc with turn rate above `turn_cap_w_free` may not be faster than the line from `max_v` down to `turn_cap_v` at `max_w`. Applies in every mode with a pose except the straight dash, also while evading. | Spin test (section 3c) and a sharp-turn run beside a tape line. Lower `turn_cap_v` if the body swings over the tape. 0 for `turn_cap_w_free` = no turn cap. |
| `parking_slow_radius_m`, `parking_v_cap` | 2.5 m, 0.3 m/s | A goal with a wanted heading (`/target_heading`: parking) is approached at most at `parking_v_cap` inside that radius. 0 radius = off. | Park three times from 0.6 m/s; raise the radius if the rover overshoots the box. |

The three caps combine: the lowest one wins. Reverse arcs and the mover dash are never capped. Tests: `tests/test_planner_polish.py`. Simulator only.

### 11b. Bridge staging (`narrow_stage_*`, `narrow_ramp_*`)

When a narrow zone is set (`narrow_zones`: flat list x0, y0, x1, y1, ... in odom, one rectangle per zone, empty = off; set it on `local_planner_node` from the surveyed course) and the goal lies at or past it, the planner does not drive straight onto the ramp. It:
1. Starts when the rover is within `narrow_stage_trigger_m` (4.0 m) of the zone. Log line `narrow staging: begins, zone ..., staging point (x,y), axis yaw ...`.
2. Drives to the staging point, `narrow_stage_dist_m` (1.2 m) before the zone entry edge on the zone axis. It counts as arrived within 0.2 m of that point (a fixed value in `narrow_staging.py`, looser than the planner `goal_tolerance`, which stops the rover earlier), or after 90 s (then it turns where it stands). After that it stops commanding the goal.
3. Turns to the axis on flat ground, stands still `narrow_stage_measure_s` (1.0 s) and measures the opening centre with the LiDAR (curb ends, ramp edges). No measurement within `narrow_stage_measure_timeout_s` (4 s): it goes on with the map line.
4. If the measured offset is above `narrow_stage_tol_m` (0.06 m) it makes a small sideways S-move (align turn, drive, back) and measures again, at most `narrow_stage_max_tries` (3) times.
5. Hands over to the narrow line tracker (`narrow_v` 0.25 m/s). On the ramp (IMU pitch above `narrow_ramp_pitch_rad` 0.08) the yaw rate is limited to `narrow_ramp_w_max` 0.15 rad/s, because the slope allows no turning.
6. Guard: a LiDAR or front-ultrasonic point inside the footprint corridor within `narrow_guard_stop_m` (0.15 m) of the nose stops it and backs off `narrow_guard_back_m` (0.25 m, only with the rear clear). A heading error above `narrow_stage_bad_yaw_deg` (25 deg) or an offset above `narrow_stage_bad_cross_m` (0.22 m) inside the zone sends it back to the staging point (`narrow_stage_retries` 2 times, then it holds `narrow_stage_hold_s` 15 s and tries one more round).

What to watch: the log lines `narrow staging:`, `narrow guard:`, `narrow: cross=... yaw_err=...` and `narrow surface mode started / ended`; the `sensor use` counters `narrow_measured`, `narrow_held`, `narrow_map_fallback` (section 11e). Many `narrow_map_fallback` cycles mean the LiDAR does not see the curbs: check the LiDAR mount height against the curb height. Tune `narrow_stage_dist_m` to the real ramp: the rover must fit its length plus turning room on flat ground. Parameters are in the Planner tab. Simulator only; the bridge, its width and ramp slope on the real course are not known.

### 11c. Reverse-commit (`rev_commit_*`)

Fault it fixes (PoC map 2): the rover stood nose to nose with a barrel (nose gap 0.12 m) for 330 s because every forward arc hit it. Now, when the nose gap is below `rev_commit_trigger_m` (0.35 m) and the rover has stood still `rev_commit_still_s` (1.5 s), it reverses STRAIGHT until the nose gap reaches `rev_commit_turn_clear_m` (0.70 m), at most `rev_commit_max_m` (1.0 m). It does not reverse when less than `rev_commit_min_m` (0.15 m) is free straight behind. Free room is the footprint clear of the obstacle memory (LiDAR and ultrasonic points), the tape map, the taped path and the boundary. After the reverse it commits to ONE side to pass the obstacle (the side stays chosen while the same obstacle blocks, no left-right flip). `rev_commit_max_tries` (3) reverses per obstacle in a 90 s window, then the older escape logic runs. `rev_commit_enabled` false turns it off. Log lines start with `reverse-commit:`. Set the trigger above the real stopping distance. Simulator and unit tests (`tests/test_detour_recovery.py`) only.

### 11d. Landmark fix gate (`checkpoint_correction_node`)

A single LiDAR match can lock onto the wrong landmark (PoC maps 3 and 6: jumps of 2.2 m and 0.9 m with a correct estimate). The gate (`fix_gate.py`): a fix smaller than `scan_match_max_jump_m` (0.35 m) is applied; a bigger one needs `scan_match_confirm_k` (3) fixes in a row within `scan_match_confirm_tol_m` (0.25 m) of each other, then it is applied in steps of at most `scan_match_max_step_m` (0.25 m). A fix is refused when the scan plane is not level (`scan_match_max_tilt_deg` 2.5), the rover turns faster than `scan_match_max_gyro` (0.3 rad/s), another offset scores within `scan_match_ambig_ratio` (0.8) of the best, or only one direction is constrained and the offset exceeds `scan_match_one_axis_max_m` (0.6 m) without a long wall (`scan_match_one_axis_min_eig` 40). Heading is never touched. The landmark map is the ASSUMED simulator layout (`landmark_map.yaml`): on the real arena survey the fixed structures or set `scan_match_enabled:=false`.

### 11e. Sensor-use counters

`local_planner_node` logs one line every `sensor_use_log_s` (30 s; 0 = off) and at shutdown, and `lane_estimator_node` logs a lane line. Example fields: `cycles`, `us_veto` (cycles in which an ultrasonic point cut a candidate arc), `us_changed_arc`, `tape_veto`, `lidar_veto`, `narrow_measured` / `narrow_held` / `narrow_map_fallback`, `lane_cue` (with percent of cycles), `tape_frames`, `tape_skipped_tilt`, `lane_frames`. Read them in the terminal of the launch, or `grep "sensor use"` in the node log. `tools/validation/robust/poc_bench.py` copies the last line into `judge.txt`. In the tuning GUI there is no panel for them; they are log lines only (use the console of the launch terminal or the log file under `~/.ros/log`).
Tape points are recorded only while the rover is level: `tape_tilt_gate` (true), `tape_tilt_angle_rad` 0.05, `tape_tilt_rate_rad_s` 0.15 and `tape_tilt_settle_s` 0.8 s decide it. A high `tape_skipped_tilt` count on a flat floor means the thresholds are too tight for the real IMU noise.

### 11f. Ultrasonic ranges (`/ultrasonic/{fl,fr,rl,rr,rear}`)

Five ultrasonic sensors on the top plate are read by the Mega (frame `0x05`, about 6 Hz sweep: one sensor every 33 ms, `docs/mega_protocol.md`) and published by `serial_bridge_node` as `sensor_msgs/Range` (`enable_ultrasonic`, field of view 0.5236 rad, range 0.05 to 2.5 m from `robot_geometry.yaml`). `local_planner_node` turns them into obstacle points (`ultrasonic_enabled`, kept `ultrasonic_mem_s` 2 s, used up to `ultrasonic_range_max_use_m` 1.8 m, dropped when a newer reading of a sensor that covers it measures free space more than `ultrasonic_clear_margin_m` beyond it). They see low curbs and close objects the LiDAR plane misses, and the rear sensor guards the back-off of the narrow guard. The mount positions and angles are ASSUMED (`ultrasonic_*` in `robot_geometry.yaml`: measure them with a tape from the chassis edge and a protractor, and enter them in the Geometry tab, group Ultrasonic mounts; the model supports only 4 corner sensors with one inset pair plus the rear centre sensor). Bench check: `ros2 topic echo /ultrasonic/fl --once` with a hand 0.3 m in front. No real sensor has been connected; no sensor part is named in the repo.

### 11g. Movers

`movers_enabled` (default `true` on the rover since 2026-12-23; `false` in the simulator launch; planner, state machine and `dynamic_obstacle_node`): `false` switches the mover logic off. Every obstacle is then an ordinary LiDAR-memory obstacle and the mover logic (bands, wait and dash) is idle. The mover definition (size, speed, straight path, crossing angle, no mover while the rover turns) is in `mover_definition.py` and the `mover_*` parameters. In `simulation.launch.py` `dynamic_obstacle_node` is not started at all while `movers_enabled` is false (checked in the live run, 2026-12-08). Launch argument `movers_enabled:=false` turns the logic off.


---

## 12. Course maps (venue)

| File | Now | What to do at the venue |
|---|---|---|
| `src/igvc_bringup/config/landmark_map.yaml` | real-rover branch: EMPTY template (`segments: []`), fix off | survey the real fixed structures (see `docs/real_rover/ROUTE_AND_MAP.md`), then `scan_match_enabled:=true landmark_map:=...` |
| `src/igvc_bringup/config/checkpoint_map.yaml` | empty (`checkpoints: {}`); nothing reads it: QR codes only select the route, never the pose | nothing to do. Do not enter QR tag positions: they are not used |
| `start_yaw` (`pose_estimator_node`) | 0.0 | the rover heading at the start line in the course frame |
| `route_file`, `require_route` (`task_state_machine_node`) | `route_file` empty, `require_route` false on master | write a route YAML (`waypoints: [[x, y, "description"], ...]`) from measured positions and set `route_file`. With `require_route` false and no route the node drives the built-in SIMULATOR arena course. The `real-rover` branch sets `require_route` true (no route = ERROR + IDLE). The `poc_bench_*` routes in `poc_routes/` fit the simulated maps only |

---

## 13. Final checks on the real rover (same as the sim stages)

Run after steps 1 to 12, with `require_route: true` and a route of your own, a person at the E-stop and `/speed_limit` 0.3 m/s for the first runs. Never ran on hardware: every line below is a target, not a result. The step-by-step commands are in [BRINGUP_GUIDE.md](bringup/BRINGUP_GUIDE.md) section 10.1 and step (l).

1. Straight 10 m and stop: stop error < 0.15 m.
2. Ramp up and down: no stall, no slip-out.
3. Cone in the lane: passes without touching the tape or the cone; then back to the lane centre.
4. Blocked nose (barrel in the lane, nose gap about 0.1 m): `reverse-commit:` in the log, straight reverse at most 1.0 m, passes on one side, no touch (section 11c).
5. Traffic sign: the correct action within 1 m of the sign; each real sign gets a box in the Camera tab with a true distance within 0.3 m (section 9b).
6. Parking: position < 0.15 m, heading < 5°.
7. Bridge: `narrow staging: begins` in the log, stops within 0.2 m of the staging point, enters with a measured offset < 0.06 m, no wheel on a curb, at most 2 guard retries (section 11b).
8. Bend: the body stays inside the tape at the speed that `max_lat_accel` allows (section 11a).
9. Cameras: RMS reprojection error < 0.5 px, ground error < 2 cm (BRINGUP_GUIDE step (k2)).
10. Ultrasonics: all five `/ultrasonic/*` ranges read 0.30 m within 0.03 m at 0.30 m (section 11f).
11. E-stop and watchdog: the button stops everything at once, `/estop` is `true` and the planner holds; a software `false` does not lift a hardware latch; pulling the USB cable stops the motors within 0.5 s.
12. No route: with `require_route: true` and no `route_file`, the rover stays IDLE and `/cmd_vel` is zero.

---

## Record (fill in on the rover)

| Step | Parameter | Sim value | Measured | Date | By |
|---|---|---|---|---|---|
| 1 | wheel_radius | 0.09 | | | |
| 1 | camera_pitch | 0.0 (0.08 with one camera) | | | |
| 2 | BATTERY_DIVIDER_RATIO | 4.0 | | | |
| 3b | MOTOR_MIN_DUTY | 0.0 | | | |
| 3c | motor_gain | 1.0 | | | |
| 3c | motor_tau | 0.25 | | | |
| 3c | motor_turn_k | 0.0 | | | |
| 3d | stop distance @0.6 m/s | — | | | |
| 4 | yaw drift 5 min | — | | | |
| 5 | flow_scale_init | 1.0 | | | |
| 6 | icr_x | 0.04 | | | |
| 7 | 20 m loop error | — | | | |
| 9 | camera_focal_px | 453.4 | | | |
| 9 | lane view window | 1.15–2.41 m | | | |
| 10 | grip_min_current_a | 0.30 | | | |
