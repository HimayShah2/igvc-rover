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
| `wheel_radius` | 0.10 m | Measure the wheel diameter and divide by 2. Better: roll the wheel 1 turn on the floor, then radius = distance / 2π |
| `track_width` | 0.653 m | Left wheel centre to right wheel centre |
| `wheelbase` | 0.754 m | Front axle to rear axle |
| `footprint_length` / `footprint_width` | 0.954 / 0.733 m | The overall outer size, WITH anything that sticks out (arm in stow pose, bumpers, cables). The planner uses this for every collision check |
| `lidar_x`, `lidar_z` | 0.425 / 0.15 m | LiDAR centre ahead of / above `base_link`. In the URDF `base_link` is the point on the ground between the wheels (the wheel joints sit `wheel_radius` above it; `base_footprint` is at the same place). Frames follow REP 103: +x forward, +y left, +z up, +yaw counter-clockwise |
| `camera_x`, `camera_z`, `camera_pitch` | 0.325 m / 0.40 m / 0.08 rad | Camera lens position, and the nose-down angle. **This is critical for lane detection**: a 0.02 rad pitch error moves the tape about 0.1 m at 2 m range |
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
- the speed at 100 % duty must be near `V_FULL_DUTY_M_S` = 0.628 m/s (60 RPM × r 0.10). The planner's `max_v` (0.6 m/s) must
  stay BELOW the real top speed, so the controller keeps some headroom.

### 3d. Acceleration
`MOTOR_SLEW_PER_S` (`config.h`, 4.0 = full duty in 0.25 s). If the rover jerks, tips the arm, or the wheels slip at a start,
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
4. `scan_fov_deg` / `min_angle_deg` / `max_angle_deg` (now 160°, -80..+80): set them to what the mount really sees (the arm
   and the chassis may block parts).
5. Cones: check that a real traffic cone is seen at 3 m (thin legs or a black cone can return few points).

---

## 9. Camera and lane detection

1. Intrinsics: calibrate the real camera with a checkerboard (`camera_calibration` package). Set `camera_hfov` and
   `camera_focal_px` in `robot_geometry.yaml` from the result (now ASSUMED 78° diagonal).
2. Pose: set `camera_x/z/pitch` from step 1. Check it: put 2 tape strips 1.76 m apart, rover centred. `/lane_offset_v2`
   must read x ≈ 0. Move the rover 0.3 m left: x must read about +0.3 m (± 0.05).
3. View window: in the sim the camera sees the ground from 1.15 m to 2.41 m ahead. On a R 1.5 m bend, the inner tape is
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

---

## 10. Arm and gripper (3-DOF + gripper, RKI-1248 servos, 6–7.4 V rail)

1. Servo zero: command 0 rad on each joint. Measure the real angle with a protractor. Correct the horn position, or add an
   offset in firmware.
2. Direction: a positive command must move each joint the way the URDF says.
3. Limits: drive each joint slowly to its limit (`arm_*_min` / `arm_*_max` in `robot_geometry.yaml`). The arm must not hit the deck, the camera or the LiDAR.
4. Stow pose (`arm_stow_deg`): check it from the camera. The arm and the closed gripper must be OUT of the camera view.
5. Grip current: `GRIP_AMPS_PER_VOLT` (`config.h`, 2.0, UNVERIFIED for the real sensor). Measure the current with nothing in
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

1. Straight 10 m and stop: stop error < 0.15 m.
2. Ramp up and down: no stall, no slip-out.
3. Cone in the lane: passes without touching the tape or the cone; then back to the lane centre.
4. Traffic sign: the correct action within 1 m of the sign.
5. Parking: position < 0.15 m, heading < 5°.
6. E-stop and watchdog: the button stops everything at once; pulling the USB cable stops the motors within 0.5 s.

---

## Record (fill in on the rover)

| Step | Parameter | Sim value | Measured | Date | By |
|---|---|---|---|---|---|
| 1 | wheel_radius | 0.10 | | | |
| 1 | camera_pitch | 0.08 | | | |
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
