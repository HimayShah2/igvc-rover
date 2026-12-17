# Pi agent guide: install and test the real rover (branch `real-rover`)

This guide is for an AI agent (or a team member) working ON the Raspberry Pi 5. Follow the steps in order. Stop at the first step that fails, write down the exact output, and report it. Do not "fix" a failure by changing parameters to make a check pass.

Nothing in this branch has run on the real rover yet. Every value marked ASSUMED or "measure on site" is a guess.

## 0. Rules for the agent (read first)

1. **Safety:**
   - The wheels must be OFF the ground for every test before step 9.
   - A human must have a hand on the hardware E-stop whenever the motors have power.
   - Never start `rover_start` with the wheels on the ground unless the human says so.
2. **Processes:**
   - Never use `pkill`, `killall` or pattern kills. Stop only the processes you started, by their PID, or with Ctrl-C in your own terminal.
   - Bound every probe with `timeout`.
3. **Privileges and files:**
   - Never use `sudo` with a password you type. If a step needs sudo, ask the human to run it.
   - Do not edit `CLAUDE.md`/`AGENTS.md`, the topic contract, or the firmware pins. Report what you think is wrong instead.
4. **Git:** do not commit or push from the Pi unless the human asks. If you do commit, add no Co-Authored-By or AI line.
5. **Reporting:** report what you SAW (command + output), not what should happen.

## 1. What is on this rover

| Part | Connected to | Read by | Topic |
|---|---|---|---|
| BNO085 IMU | Pi I2C bus 1 (pins 3/5), address 0x4A | `bno08x_driver` (rotation vector WITH magnetometer) | `/imu/data` |
| MTF-02P flow + ToF | Pi UART `/dev/ttyAMA0`, 115200 | `serial_bridge_node` (`flow_port`) | `/vo_speed` |
| Arduino Mega 2560 | Pi USB (`/dev/ttyMEGA` alias) | `serial_bridge_node` | `/cmd_vel` in; `/encoder_state`, `/battery_voltage`, ultrasonics, `/estop` out |
| 6 motors + 2 MD20Amp drivers (one per side) | Mega pins 5 (PWM) / 2 (DIR) left and 6 (PWM) / 7 (DIR) right | Mega firmware | none |
| 5 ultrasonics | Mega pins 32-41 (FL 32/33, FR 34/35, RL 36/37, RR 38/39, REAR 40/41) | Mega firmware | via `serial_bridge_node` |
| Hardware E-stop | Mega pin 30 | Mega firmware | `/estop` |
| RPLiDAR | Pi USB (`/dev/rplidar`) | `sllidar_node` | `/scan` |
| Top USB camera (signs) | Pi USB (`/dev/video_top`, or a `/dev/v4l/by-id/...` path) | `v4l2_camera` | `/camera/image_raw` |
| Bottom USB camera (zone edges, optional) | Pi USB (`/dev/video_down`) | `v4l2_camera` | `/camera_down/image_raw` |

## 2. Get the code

```bash
cd ~/igvc-rover
git status                      # must be clean; if not, report and stop
git fetch origin
git checkout real-rover
git pull --ff-only origin real-rover
git log --oneline -3            # report the top commit hash
```

## 3. Build

```bash
source /opt/ros/jazzy/setup.bash
cd ~/igvc-rover
colcon build --symlink-install 2>&1 | tail -20
```

**PASS:** `Summary: N packages finished` with no `Failed` line. The vendored `sllidar_ros2` may print `-Wpedantic` zero-size-array warnings; those are known and OK.

Then, in a NEW shell:
```bash
source ~/igvc-rover/tools/real/rover_env.sh
rover_help
ros2 pkg prefix igvc_bringup    # must print a path inside ~/igvc-rover/install
```

## 4. Static checks (no hardware needed)

```bash
cd ~/igvc-rover
python3 tools/validation/validate_workspace.py | tail -3     # PASS: "ALL CHECKS PASSED"
python3 tools/wiring/check_wiring.py | tail -3                # PASS: no failed checks
python3 -m pytest -q tests 2>&1 | tail -3                     # PASS: "N passed", 0 failed (xfailed is OK)
```

pytest can take several minutes on the Pi. If it is too slow, run it with `timeout 1800`.

## 5. Devices present

```bash
ls -l /dev/ttyAMA0 /dev/rplidar /dev/ttyMEGA /dev/video* 2>&1
ls -l /dev/v4l/by-id/ 2>&1
i2cdetect -y 1                  # PASS: 4a (BNO085); 2d = UPS HAT, if fitted
pinctrl get 14-15               # PASS: both show TXD0 / RXD0 (UART0 for the MTF); no serial console on them
grep -c 'console=ttyAMA0' /proc/cmdline   # PASS: 0
vcgencmd get_throttled          # PASS: throttled=0x0 (0x50005 = under-voltage now and since boot: fix the Pi power first)
groups                          # must include dialout, video, i2c
```

If a device is missing, report it. Do not create udev rules yourself; ask the human.

## 6. Flash the Mega (once, after any firmware change)

The firmware is in `firmware/mega_controller` (PlatformIO). The current firmware has `IMU_ENABLE 0` (the IMU is on the Pi) and the ultrasonics on pins 32-41.

```bash
cd ~/igvc-rover/firmware/mega_controller
pio run                         # PASS: SUCCESS
pio run -t upload --upload-port /dev/ttyMEGA
```

If `pio` is not installed on the Pi, ask the human to flash from the laptop with the same commands.

## 7. Sensor checks, one at a time (wheels off the ground, motors may stay unpowered)

Start the whole stack WITHOUT a route. It must not move:
```bash
source ~/igvc-rover/tools/real/rover_env.sh
timeout 120 rover_dry           # leave it running in this terminal
```

In a second terminal (`source ~/igvc-rover/tools/real/rover_env.sh` first):
```bash
ros2 node list
ros2 topic info /imu/data       # PASS: Publisher count: 1 (bno08x_driver)
ros2 topic hz /imu/data         # PASS: about 100 Hz
ros2 topic hz /scan             # PASS: about 10 Hz
ros2 topic hz /camera/image_raw # PASS: 15-30 Hz
ros2 topic echo /vo_speed --once
ros2 topic echo /battery_voltage --once   # compare with a multimeter on the pack
ros2 topic echo /estop --once
ros2 topic info /cmd_vel        # PASS: exactly 1 publisher (local_planner_node)
ros2 param get /local_planner_node lane_enabled      # PASS: False
rover_check                     # topic rate summary
```

Then check each sensor by hand:
1. **IMU heading.**
   - Turn the rover by hand 90° left, and check that `/imu/data` yaw increases by about +1.57 rad (REP 103: left = +).
   - Do one slow 360° turn with the motors OFF, then again with the motors running (wheels off the ground). If the heading jumps or drifts more than about 5° near the running motors, report it. The fallback is `game_rotation_vector:=true` (no magnetometer), but the human decides.
2. **Flow axes.** Hold the rover about 10 cm above a textured floor and push it forward: `/vo_speed` x must be positive. Push it left: y must be positive. Report the signs. If they are wrong, the parameters to fix are `flow_sign_x`, `flow_sign_y` and `flow_swap_axes`.
3. **Ultrasonics.** Put your hand in front of each sensor (FL, FR, RL, RR, REAR) in turn. Check that the matching range drops. Report any sensor that shows the wrong position or does not react.
4. **E-stop.**
   - Press the switch: `/estop` must go `true`.
   - Release the switch, then run `rover_clear`: `/estop` must go `false`.
   - With the motor power on and a test `/cmd_vel`, measure the `SLP` pin of each MD20Amp driver (net `EN-ESTOP`) with a multimeter: it must be below 0.8 V while the switch is pressed (UNVERIFIED limit; the board must have an `SLP` pin, else see `WIRING_HARNESS.md` section 7 fallback).
5. **LiDAR.** Put a box 1 m in front of the rover: it must appear in `/scan` and in `/obstacle_list`.
6. **Top camera.** Hold a printed STOP sign 3 m in front of the rover. The annotated image on the laptop GUI must show the detection.

Stop `rover_dry` with Ctrl-C in its own terminal.

## 8. Calibrations (the human does these, the agent records the numbers)

In this order:
1. **Top camera intrinsics.**
   - Print `docs/bringup/checkerboard_9x6_25mm.pdf` at 100 % and glue it to a flat board.
   - Measure 9 squares in a row and divide by 9; this is the square size in metres, for example 0.0249.
   - Run `python3 tools/calibration/camera_intrinsics.py --camera top --square <measured>` (`--camera` is required: `top` = `/camera/image_raw`, `bottom` = `/camera_down/image_raw`; `--square` is in metres; `--help` lists the rest).
   - PASS: RMS below 0.5 px.
2. **Flow scale (distance).** Tape a 4.0 m straight on a floor like the venue floor. Drive it slowly at the run speed. Compare the `/pose` x with the tape and adjust `flow_scale_init` (`pose_estimator_node`; the file value is 1.0, the Gazebo 1.03 is NOT a rover value) until the error is below 5 cm. Repeat on each floor type.
3. **Turn centre `icr_x`.** Make two 180° turns, then compare the `/pose` with where the rover really ends. The parameter is `icr_x` (`pose_estimator_node`); the current 0.04 m is a simulator value.
4. **Sign colours** under the venue light (`sign_red_*` parameters in the GUI).
5. **Bottom camera** (needed with `axis_fixes`, which is ON by default): calibrate it with `camera_intrinsics.py --camera bottom --square <measured>`, measure the mount height and tilt with `camera_mount.py --camera bottom --board-x <m>` and teach the mat edge colour: `ros2 service call /zone_edge_node/learn_colour std_srvs/srv/Trigger` with the tape in view. Copy the logged range into `zone_hsv_low` / `zone_hsv_high`; retune `zone_row_fraction` (0.3) and `zone_min_rows` (2), all sim-tuned in `rover_params.yaml`. Measure `ramp_lead_m` of `pose_fix_node` (file value 0.0; Gazebo 0.05 is NOT a rover value): drive onto the ramp slowly and note the distance of `base_link` behind the ramp foot when the log reports the pitch crossing `pitch_on_deg` (3.5).
6. **Slip detector.** On flat ground it must NOT report slip. The simulator showed false alarms; report what you see.

Write every measured value into a file `~/calibration_<date>.md` and give it to the human. Do not edit the repo parameter files unless the human says so.

## 9. Floor tests (the human at the E-stop, low speed first)

Set the venue files and start:
```bash
source ~/igvc-rover/tools/real/rover_env.sh
export IGVC_ROUTE=$IGVC_WS/tools/real/routes/competition_2026_route.yaml
export IGVC_MAP_FILE=$IGVC_WS/tools/real/routes/competition_2026_map.yaml
rover_start
```

`axis_fixes` (env var `IGVC_AXIS_FIXES`, default `true`) starts `pose_fix_node` and keeps `zone_edge_node` armed for the whole run. It starts the bottom camera driver (`/dev/video_down`), so the bottom camera must be fitted and calibrated (step 8.5). Without it run `export IGVC_AXIS_FIXES=false` BEFORE `rover_start`. The `fix` log lines come from `pose_fix_node` (ids 210-214, gate 0.8 m, single axis, heading never changed).

The route and the map are ASSUMED from the drawing. On site, measure the real zones with a tape from the START box centre and edit the two YAML files first. If the field differs a lot from the drawing, use `export IGVC_MAP_FILE=` (empty = soft map off).

Placement: put the rover in the START box, near the centre, with the nose SQUARED to the box edge. The heading matters most. If it is far off centre, measure the offset and set `IGVC_START_X`/`IGVC_START_Y` (m) before `rover_start`.

Test in this order, one at a time, each at low speed (`ros2 topic pub --once /speed_limit std_msgs/msg/Float32 "{data: 0.3}"`):
1. 4 m straight to NAV STOP: the rover stops inside the box and holds 4 s.
2. The static box: it detours with no contact and comes back to the route.
3. The ramp and the uneven patch: it climbs with no stall. A pitch above 3° makes it ignore the LiDAR on the slope; the ultrasonics stay on.
4. The STOP sign: one halt, then it goes on.
5. PARK: the whole footprint stops inside the box.

For each run, report: PASS/FAIL per item, the final position measured with a tape, and the log lines with `fix`, `reverse-commit`, `STOP` and `stall`.

## 10. What to send back to the human

- The commit hash tested.
- Steps 3-7: each PASS/FAIL with the output.
- The calibration file from step 8.
- Step 9: results per run.
- Anything that looked wrong, even if it did not stop the test.
