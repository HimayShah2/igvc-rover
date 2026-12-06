# Rover Bring-Up Documents (index)

GUJCOST Robofest 6.0 rover: Raspberry Pi 5 + one Arduino Mega 2560, Ubuntu 24.04, ROS 2 Jazzy.

**Status.** Nothing in these guides was run on the real rover. Values the repo does not confirm are marked **ASSUMED**. Where two documents disagree, the guides follow: (1) code and firmware, (2) `CLAUDE.md`, (3) `docs/BOM_FINAL.md` and `docs/INVENTORY_FINAL.md`, (4) older documents.

## Which guide to read when

| You want to | Read | Time |
|---|---|---|
| Set up your PC for the simulator and the tests | [SETUP_DEV_PC.md](SETUP_DEV_PC.md) | once per PC |
| Prepare the Raspberry Pi 5 and build the workspace on it | [SETUP_RASPBERRY_PI.md](SETUP_RASPBERRY_PI.md) | once per Pi |
| Build and flash the Mega firmware, confirm the serial link | [SETUP_FIRMWARE.md](SETUP_FIRMWARE.md) | after every firmware or `config.h` change |
| Wire the rover, check a pin, make the harness, plan the ground and USB | [WIRING_HARNESS.md](WIRING_HARNESS.md) | before first power |
| Power on the real rover for the first time, test every part, calibrate | [BRINGUP_GUIDE.md](BRINGUP_GUIDE.md) | once, then after changes |
| Start and stop the simulator or the rover on a normal day | [STARTUP_SHUTDOWN.md](STARTUP_SHUTDOWN.md) | every day |
| See why a part works as it does (power, PWM, E-stop, protocol, math) | [BRINGUP_GUIDE.md](BRINGUP_GUIDE.md) sections 2 to 8 | |
| Find a symptom and its fix | [BRINGUP_GUIDE.md](BRINGUP_GUIDE.md) section 11 | |
| Tune parameters, set geometry and sensor mounts, follow the tuning guide in a window | [TUNING_GUI.md](TUNING_GUI.md), values explained in [TUNING_PARAMETERS.md](TUNING_PARAMETERS.md) | every tuning session |
| List what is still unconfirmed | [BRINGUP_GUIDE.md](BRINGUP_GUIDE.md) appendices C, D, E | |

Suggested order for a new teammate: SETUP_DEV_PC, then WIRING_HARNESS and SETUP_FIRMWARE, then SETUP_RASPBERRY_PI, then BRINGUP_GUIDE section 10, then STARTUP_SHUTDOWN part B.

## Diagrams (`diagrams/`)

| Figure | File | Content |
|---|---|---|
| 1 | [01_system_block.svg](diagrams/01_system_block.svg) | system block diagram |
| 2 | [02_power_tree.svg](diagrams/02_power_tree.svg) | power tree, fuses, wire |
| 3 | [03_battery_divider.svg](diagrams/03_battery_divider.svg) | battery divider on A1 |
| 4 | [04_bts7960_channel.svg](diagrams/04_bts7960_channel.svg) | one BTS7960 side |
| 5 | [05_bno085_i2c.svg](diagrams/05_bno085_i2c.svg) | BNO085 on I2C |
| 6 | [06_mtf02p_level_shifter.svg](diagrams/06_mtf02p_level_shifter.svg) | MTF-02P through a level shifter |
| 7 | [07_estop_loop.svg](diagrams/07_estop_loop.svg) | E-stop loop and relay |
| 8 | [08_frame_layout.svg](diagrams/08_frame_layout.svg) | serial frame layout |
| 9 | [09_frames_mounting.svg](diagrams/09_frames_mounting.svg) | frames and sensor mounts |
| 10 | [10_full_wiring_schematic.svg](diagrams/10_full_wiring_schematic.svg) | full wiring schematic |
| 11 | [11_mega_pinout.svg](diagrams/11_mega_pinout.svg) | Mega pin-out |
| 12 | [12_ground_star.svg](diagrams/12_ground_star.svg) | star ground and return paths |
| 13 | [13_usb_topology.svg](diagrams/13_usb_topology.svg) | USB topology of the Pi |

The SVG files are hand-written. They were checked as valid XML and for text that overflows its box. They were not looked at in a full-size renderer.

## Files that exist only on the `real-rover` branch

`docs/real_rover/README.md`, `docs/real_rover/DEPLOY.md`, `docs/real_rover/BRINGUP_AND_TEST.md`, `tools/real/check_serial_ports.py`, `tools/real/check_topic_rates.py`, `tools/real/check_estop.py`. Read one with `git show origin/real-rover:<path>`, for example:

```bash
git show origin/real-rover:docs/real_rover/DEPLOY.md
```

## Known doc errors (still wrong elsewhere; not edited here)

Found while writing these guides. Each line says where and what is right.

| # | Where | What is wrong | What is right |
|---|---|---|---|
| 1 | `docs/wiring_guide.md` | It is the ESP32 design: GPIO pins, encoders, MG996R, 40 A fuse, 20 Ah. Other documents still link to it for wiring (`docs/real_rover/DEPLOY.md` section 5, `BRINGUP_AND_TEST.md` section 1) | `firmware/mega_controller/include/config.h` and [WIRING_HARNESS.md](WIRING_HARNESS.md). Its section 4 (star ground, noise rules) is still valid |
| 2 | `docs/COMMANDS.md` section 5 | `speed_source` default `encoders` | The launch default is `flow`. `encoders` raises an error: there are no encoders |
| 3 | `docs/COMMANDS.md` section 6 | Clears the E-stop with `--once` `false` | The bridge needs a true to false edge: publish `true`, then `false` (`-t 1 -w 1`) |
| 4 | `docs/real_rover/BRINGUP_AND_TEST.md` step 3.3 (real-rover branch) | A single `false` clears the E-stop | Same: `true`, then `false` (BRINGUP_GUIDE section 5.2) |
| 5 | `docs/COMMANDS.md` section 4 | `sim_flow` default `false` | `simulation.launch.py` declares `sim_flow` default `true` |
| 6 | `docs/COMMANDS.md` section 6, `CLAUDE.md` section 3 | Node name `simulated_esp32_bridge` | The node is `simulated_mega_bridge` (`simulation.launch.py`) |
| 7 | `docs/real_rover/DEPLOY.md` section 7 (real-rover branch) | Lists `enable_lidar`, `enable_camera_driver`, `rviz` as arguments of `rover_bringup.launch.py` | The first two are arguments of `sensors.launch.py` and are not forwarded. `rviz` is an argument of `display.launch.py`, also not forwarded; the full stack uses its defaults |
| 8 | `README.md` section 9 | `flock /tmp/gz.lock` | The test scripts lock `/tmp/claude-1000/gz.lock` (`poc_bench.py`, `s9_batch.py`) |
| 9 | `docs/COMMANDS.md` sections 7 and 11 | "CPR" in the data-path test row, "QR checkpoint positions" for `checkpoint_file` | No encoders. The QR pose correction was removed; `checkpoint_file` is unused |
| 10 | `docs/VISUAL_SIMULATION_GUIDE.md` | Shows APF force arrows and says APF guides the rover | APF is retired. The planner is the rollout planner (`CLAUDE.md` section 4.C) |
| 11 | `tools/README.md`, `tools/bringup/README.md`, `tools/validation/robust/README.md`, `docs/architecture.md` | Links are `file:///home/himayspc/...` absolute paths | Use relative links |
| 12 | `tools/bringup/CALIBRATION.md`, `tools/bringup/calibrate_kinematics.py` | Encoder-tick procedures | No encoders. Use `docs/REAL_ROVER_TUNING_GUIDE.md` |
| 13 | `tools/setup_udev_rules.sh` | Copies from `/home/himayspc/igvc-rover-master/...` | On another PC copy `tools/99-igvc-rover.rules` by hand |
| 14 | `requirements.txt` | Header says Raspberry Pi 5; lists `ultralytics`, `scipy`, `transforms3d`, `rich` that no repo file imports; `pip install -r` is refused on Ubuntu 24.04 (externally managed) | Use the apt packages in SETUP_DEV_PC.md |
| 15 | `CLAUDE.md` | RMCS-5030 motors with encoders, 3 BTS7960, 6 PWM channels, MG996R, `pose_estimator_node` subscribes `/encoder_state`, QR checkpoint reset | Rhino IG32, no encoders, 4 modules on 2 PWM pairs, RKI-1248, no such subscriber, QR reset removed (BRINGUP_GUIDE Appendix D) |
| 16 | `docs/camera_recommendations.md` | Mentions ESP32 boards | One Mega |

The first 15 contradictions of the repo are in [BRINGUP_GUIDE.md](BRINGUP_GUIDE.md) Appendix D. Items 3, 5, 6, 7, 8, 10, 11, 13, 14 and 16 above are NEW here (not in Appendix D).
