# Delegate brief, round 2 (2026-11-26)

Read `docs/DELEGATE_BRIEF.md` first for the rules. They still apply. This file adds five tasks.
The findings in tasks 1 and 3 came from a code read by the planning agent. **Verify each one against the code before you change anything.** If a finding is wrong, say so in your report and skip it.

## Rules (short form)
* Source the workspace: `source /opt/ros/jazzy/setup.bash && source install/setup.bash`.
* Bound every probe with `timeout`. Kill only PIDs you started, by literal PID. Never use `pkill -f` or `killall`.
* Before and after each sim run, confirm 0 leftover `gz sim` / `igvc_` processes. Use your own `ROS_DOMAIN_ID` (51-54) and `GZ_PARTITION`.
* Do not edit: `src/igvc_planning/`, `src/igvc_description/urdf/rover.urdf.xacro`, `igvc_arena.sdf` physics, `tools/validation/robust/{harness,common,s0_*,s1_*}.py`.
* Do not push to GitHub. Local commits only, and only in task 2.
* Report only what ran: the command and the pass/fail counts.

## Task 1. Interface contract fixes (highest priority)
Check each finding. Fix the real ones.
1. `serial_bridge_node.py` (about line 89) writes ArmCmd (0x11) to `ser_motor`. The arm has its own firmware, `esp32_arm_controller`. Route 0x11 and read 0x02 on the arm serial port. Add a parameter for the arm port.
2. `docs/esp32_protocol.md` says int16 payloads. The code and firmware use float32 and int32. The code is the truth. Update the doc.
3. `sensors.launch.py` can start `bno08x_driver`, `bno085_i2c_node` and the ESP32 serial IMU. Make sure only one of them publishes `/imu/data`. Add a launch argument `imu_source` with a safe default.
4. `pose_estimator_node.py` (about line 113): `checkpoint_id 99` skips the jump check. Put it behind a `test_mode` parameter that defaults to false. Make the tests that use it set the parameter.
5. IMU mode in the firmware: it uses `enableRotationVector`. Add a config option for Game Rotation Vector (no magnetometer). Default to Game Rotation Vector. Note in the docs that heading drifts about 0.5 deg/min.
6. Write down what the 6 ESP32s do. There are 3 firmware targets. Add a table to `docs/UPDATES.md` that lists the assumed role of each board and marks the unknown ones as "open question".
7. LiDAR driver: `sensors.launch.py` should use one stock LiDAR driver (the vendored `sllidar_ros2` or `rplidar_ros`) with a launch argument. Remove the dead branch. Camera: add a `camera_ros` (libcamera) launch branch for the Pi Camera Module 3, off by default in sim.
8. Add a loopback test: encode and decode every message ID against the firmware struct layout. Put it in `tests/`.

Accept: `pytest tests/` passes, and `python3 tools/validation/validate_workspace.py --strict-firmware` passes.

## Task 2. Repo hygiene
1. Make the remaining `file:///home/himayspc/...` texture paths relative.
2. Add `sim.log`, `_variant_*.sdf` and `tools/validation/robust/results/*.json` temp files to `.gitignore` where appropriate.
3. Make one **local** commit per theme (firmware, perception, simulation, validation, docs). End each message with: `Co-Authored-By: Claude Sonnet 5.5 <noreply@anthropic.com>`. Do not push.
4. Run `python3 tools/validation/validate_workspace.py` before each commit. It must show 0 errors.

## Task 3. Make the simulated sensors less optimistic
Today `loc_drift` shows 0.0 deg yaw error because IMU yaw is ground truth plus small noise. Edit `simulated_esp32_bridge.py` only.
1. Add a yaw-bias random walk (parameter, default about 0.5 deg/min).
2. Add a wheel scale-factor error (parameter, default 1.0, test with 1.02).
3. Add slip-driven tick over-count on low-friction tiles.
4. Make all of it parameter-controlled, with the old behaviour available as the default for the S1 suite.
5. Re-run `loc_drift.py` with the new noise on. Report the drift numbers. Re-run `s1_navigation.py` with the default parameters. It must still pass 12/12.

## Task 4. Hardware bring-up kit (parallel work, no sim needed)
Put it in `tools/bringup/`.
1. udev rules for the 6 ESP32s and the LiDAR (aliases such as `/dev/esp32_motor_a`). Mark unknown serial numbers as placeholders.
2. `bench.launch.py`: starts only the real drivers and the serial bridge, with no Gazebo.
3. A rosbag recording script (scan, image, imu, encoder_state, cmd_vel, pose).
4. Calibration procedures as a short markdown file plus helper scripts: effective track width (10-turn spin), wheel radius (roll a measured distance), camera intrinsics and extrinsics, LiDAR yaw offset, BNO085 tare.
5. A wheels-off-ground motor and watchdog test that runs against real serial. It must follow the checks in `data_path.py` and `s6_estop_watchdog.py`.
Nothing here can run without hardware. State that plainly in the README. Run only the parts you can (syntax check, `--help`, the launch file in dry mode).

## Task 5. Docs refresh
1. `docs/UPDATES.md`: add the S1b lane result (1/4 on a quiet machine, 0/4 under load), the checkpoint gate, the raw point memory and the `traversable_zones` parameter.
2. `CLAUDE.md` and `AGENTS.md` (keep them identical): add `/lane_offset` and `/estop` to the topic table in section 3.
3. `docs/SPEC_CONFLICTS.md`: the 31 kg mass row is stale. The model is now 14.7 kg. Fix it.
4. Update `tools/validation/robust/README.md` for `s1b_lane.py`.

## Order and report
Do the tasks in the order 1, 3, 2, 5, 4. Report per task: what you found, what you changed, the command you ran, and the counts. Say which findings were wrong or could not be verified.
