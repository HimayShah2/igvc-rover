# Rover Bring-Up Documents (index)

GUJCOST Robofest 6.0 rover: Raspberry Pi 5 + one Arduino Mega 2560, Ubuntu 24.04, ROS 2 Jazzy.

**Status.** Nothing in these guides was run on the real rover. Values the repo does not confirm are marked **ASSUMED**. Where two documents disagree, the guides follow: (1) code and firmware, (2) `CLAUDE.md`, (3) `docs/BOM_FINAL.md` and `docs/INVENTORY_FINAL.md`, (4) older documents.

## Which guide to read when

| You want to | Read | Time |
|---|---|---|
| Set up your PC for the simulator and the tests | [SETUP_DEV_PC.md](SETUP_DEV_PC.md) | once per PC |
| Prepare the Raspberry Pi 5 and build the workspace on it | [SETUP_RASPBERRY_PI.md](SETUP_RASPBERRY_PI.md) | once per Pi |
| Build and flash the Mega firmware, confirm the serial link | [SETUP_FIRMWARE.md](SETUP_FIRMWARE.md) | after every firmware or `config.h` change |
| Wire the rover, check a pin, make the harness, plan the ground and USB | [WIRING_HARNESS.md](WIRING_HARNESS.md), one-page [WIRING_CARD.md](WIRING_CARD.md), generated [WIRING_NETLIST.md](WIRING_NETLIST.md) | before first power |
| Power on the real rover for the first time, test every part, calibrate | [BRINGUP_GUIDE.md](BRINGUP_GUIDE.md) | once, then after changes |
| Start and stop the simulator or the rover on a normal day | [STARTUP_SHUTDOWN.md](STARTUP_SHUTDOWN.md) | every day |
| See why a part works as it does (power, PWM, E-stop, protocol, math) | [BRINGUP_GUIDE.md](BRINGUP_GUIDE.md) sections 2 to 8 | |
| Find a symptom and its fix | [BRINGUP_GUIDE.md](BRINGUP_GUIDE.md) section 11 | |
| Tune parameters, set geometry and sensor mounts, follow the tuning guide in a window | [TUNING_GUI.md](TUNING_GUI.md), values explained in [TUNING_PARAMETERS.md](TUNING_PARAMETERS.md) | every tuning session |
| Tune the planner caps, bridge staging, reverse-commit, ultrasonic ranges, landmark fix gate, sign and light detector, one or two cameras | [REAL_ROVER_TUNING_GUIDE.md](../REAL_ROVER_TUNING_GUIDE.md) sections 9a, 9b, 11a to 11g | every tuning session |
| Calibrate the cameras with the checkerboard (PDF in this folder) | [BRINGUP_GUIDE.md](BRINGUP_GUIDE.md) section (k2) | once per camera |
| List what is still unconfirmed | [BRINGUP_GUIDE.md](BRINGUP_GUIDE.md) appendices C, D, E | |

Suggested order for a new teammate: SETUP_DEV_PC, then WIRING_HARNESS and SETUP_FIRMWARE, then SETUP_RASPBERRY_PI, then BRINGUP_GUIDE section 10, then STARTUP_SHUTDOWN part B.

## Diagrams (`diagrams/`)

> **2026-12-17 drive change (2 MD20Amp drivers replace 6 BTS7960).** Figures 7, 10, 14 (generated), 1 and 11 (labels edited) are current. **TODO, still show the old BTS7960 design:** Figure 2 (`02_power_tree.svg`), Figure 4 (`04_bts7960_channel.svg`), Figure 12 (`12_ground_star.svg`) and `protection_*` (made by `tools/docs/gen_protection_diagrams.py`). Do not wire from them.

| Figure | File | Content |
|---|---|---|
| 1 | [01_system_block.svg](diagrams/01_system_block.svg) | system block diagram |
| 2 | [02_power_tree.svg](diagrams/02_power_tree.svg) | power tree, fuses, wire |
| 3 | [03_battery_divider.svg](diagrams/03_battery_divider.svg) | battery divider on A1 |
| 4 | [04_bts7960_channel.svg](diagrams/04_bts7960_channel.svg) | one BTS7960 side (OLD design, TODO: replaced by 2 MD20Amp drivers 2026-12-17; use Figure 10) |
| 5 | [05_bno085_i2c.svg](diagrams/05_bno085_i2c.svg) | BNO085 on I2C |
| 6 | [06_mtf02p_level_shifter.svg](diagrams/06_mtf02p_level_shifter.svg) | MTF-02P through a level shifter |
| 7 | [07_estop_loop.svg](diagrams/07_estop_loop.svg) | E-stop hardware path and truth table |
| 8 | [08_frame_layout.svg](diagrams/08_frame_layout.svg) | serial frame layout |
| 9 | [09_frames_mounting.svg](diagrams/09_frames_mounting.svg) | frames and sensor mounts |
| 10 | [10_full_wiring_schematic.svg](diagrams/10_full_wiring_schematic.svg) | Figure 10: full wiring schematic (sheet 1: power, drive, E-stop) |
| 11 | [11_mega_pinout.svg](diagrams/11_mega_pinout.svg) | Mega pin-out |
| 12 | [12_ground_star.svg](diagrams/12_ground_star.svg) | star ground and return paths |
| 13 | [13_usb_topology.svg](diagrams/13_usb_topology.svg) | USB topology of the Pi |
| 14 | [14_mega_sensors_schematic.svg](diagrams/14_mega_sensors_schematic.svg) | Figure 14: Mega, sensors, sense inputs (sheet 2) |

The SVG files are hand-written. They were checked as valid XML and for text that overflows its box. They were not looked at in a full-size renderer.

## Files that exist only on the `real-rover` branch

`docs/real_rover/README.md`, `docs/real_rover/DEPLOY.md`, `docs/real_rover/BRINGUP_AND_TEST.md`, `docs/real_rover/ROUTE_AND_MAP.md`, `tools/real/check_serial_ports.py`, `tools/real/check_topic_rates.py`, `tools/real/check_estop.py`. Read one with `git show origin/real-rover:<path>`, for example:

```bash
git show origin/real-rover:docs/real_rover/DEPLOY.md
```

## Known doc errors (what is still wrong after the 2026-12-06 doc audit)

The 2026-12-06 sync and the doc audit corrected the earlier items in CLAUDE.md, AGENTS.md, COMMANDS.md, README.md, DECISIONS.md, mega_protocol.md, VISUAL_SIMULATION_GUIDE.md, camera_recommendations.md, architecture.md, REAL_ROVER_TUNING_GUIDE.md, BOM_FINAL.md (sections 2 to 6 redone for the Rhino IG32 from `INVENTORY_FINAL.md`, with the motor currents marked as a model), the bring-up guides, the `.agents/` files, CALIBRATION.md, the tools READMEs and `requirements.txt`. The ESP32 wiring guide is archived. What is still wrong, because it sits in code, firmware, a diagram or the `real-rover` branch:

| # | Where | What is wrong | What is right |
|---|---|---|---|
| 1 | Comments in `src/igvc_bringup/launch/rover_bringup.launch.py` and `src/igvc_planning/igvc_planning/task_state_machine_node.py`, docstring of `tools/bringup/calibrate_kinematics.py`, `src/igvc_bringup/config/rover_params.yaml`, the menu text of `tools/tuning/tuner_menu.py`, a comment in `local_planner_node.py` ("brakes ... at 0.8 m/s^2") | The launch comment says the MTF-02P UART driver is not written; the planner comments still say APF; `calibrate_kinematics.py` uses encoder ticks; `rover_params.yaml` still holds `apf_*`, `max_linear_speed`, `wheel_base` 0.720 and a 4-DOF `arm_link_lengths` that no node reads; the tuner menu says "4-DOF"; the planner comment says 0.8 | Mega side (frame `0x04`) and Pi side (`enable_flow_vo`) are written but unverified; the planner is the rollout planner; there are no encoders; the geometry truth is `robot_geometry.yaml` (`wheelbase` 0.754, `arm_dof` 3); `max_decel` is 1.2. Code was not edited by the doc audit |
| 2 | `tools/bringup/99-igvc-rover.rules` | FIXED 2026-12-16: the older rules file with a serial placeholder was deleted | Install `tools/99-igvc-rover.rules` (`tools/setup_udev_rules.sh` does) |
| 3 | `docs/bringup/diagrams/02_power_tree.svg` | Shows a "30 A blade" main fuse and the 45 A max-load note; it has none of the old RMCS currents (checked with grep, not rendered). It does not show that the modelled 50 deg climb (about 40 A) is above a 30 A fuse | `docs/BOM_FINAL.md` section 4: main fuse size OPEN until the motor current is measured |
| 3b | `docs/bringup/diagrams/01_system_block.svg`, `10_full_wiring_schematic.svg`, `11_mega_pinout.svg`, `13_usb_topology.svg` | Drawn before the 5 ultrasonic sensors (Mega pins 32 to 41, frame `0x05`) and the second USB webcam (down camera) existed: they show neither | The ultrasonic pins are in `firmware/mega_controller/include/config.h` (32 to 41). `WIRING_HARNESS.md` does not list them yet; the drawings are not updated |
| 4 | `docs/real_rover/*` and `tools/real/*` on the `real-rover` branch | Not checked here (another worker) | n/a |

Nothing else is known to be wrong. That is not a proof: nothing ran on the real rover.
