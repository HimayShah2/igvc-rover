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

## Known doc errors (what is still wrong after the 2026-12-06 doc sync)

The 2026-12-06 sync corrected the 16 earlier items (CLAUDE.md, AGENTS.md, COMMANDS.md, README.md, DECISIONS.md, mega_protocol.md, VISUAL_SIMULATION_GUIDE.md, camera_recommendations.md, architecture.md, REAL_ROVER_TUNING_GUIDE.md, CALIBRATION.md, the tools READMEs, `tools/setup_udev_rules.sh`, `requirements.txt`; the ESP32 wiring guide is archived; the two real-rover branch docs are fixed on that branch). What is still wrong, because it sits in code, firmware or a file the sync did not touch:

| # | Where | What is wrong | What is right |
|---|---|---|---|
| 1 | Comments in `src/igvc_bringup/launch/rover_bringup.launch.py` and `src/igvc_planning/igvc_planning/task_state_machine_node.py`, docstring of `tools/bringup/calibrate_kinematics.py`, `src/igvc_bringup/config/rover_params.yaml` | The launch comment says the MTF-02P UART driver is not written; the planner comments still say APF; `calibrate_kinematics.py` uses encoder ticks; `rover_params.yaml` still holds `apf_*`, `max_linear_speed` and `wheel_base` 0.720 that no node reads | Mega side (frame `0x04`) and Pi side (`enable_flow_vo`) are written but unverified; the planner is the rollout planner; there are no encoders; the geometry truth is `robot_geometry.yaml` (`wheelbase` 0.754). Code was not edited by the doc sync |
| 2 | `.agents/GROUND_TRUTH.md`, `.agents/CODING_RULES.md`, `.agents/ROADMAP.md` | Still list ESP32 boards, RMCS-5030 with encoders, APF | `CLAUDE.md` sections 1 to 5. The `.agents/` folder was not edited by the doc sync |
| 3 | `tools/bringup/99-igvc-rover.rules` | Older rules with a serial placeholder, next to the working `tools/99-igvc-rover.rules` | Install `tools/99-igvc-rover.rules` (`tools/setup_udev_rules.sh` does) |
| 4 | `docs/BOM_FINAL.md` section 0 and the RMCS-5030 / MG996R maths | Old ownership assumption (RMCS-5030, 3 modules, MG996R) | A note at the top says `docs/INVENTORY_FINAL.md` wins. The numbers were not redone |

Nothing else is known to be wrong. That is not a proof: nothing ran on the real rover.
