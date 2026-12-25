# Setup: Arduino Mega 2560 firmware

Goal: build the firmware, flash it to the Mega, and prove that the Pi and the Mega talk.

**Status.** The firmware compiles and its frame layer is tested against the Python bridge on a PC (firmware README). It was never run on a wired board. The pin map in `config.h` is marked PROPOSED. Facts below come from `firmware/mega_controller/` (`README.md`, `platformio.ini`, `include/config.h`, `src/main.cpp`). Where the repo is silent the step is marked **ASSUMED**.

Related: [guide index](README.md), [wiring](WIRING_HARNESS.md), [Pi setup](SETUP_RASPBERRY_PI.md), [bring-up guide](BRINGUP_GUIDE.md) section 10 step (c), `docs/mega_protocol.md`.

## 1. Where the firmware is

| File | Purpose |
|---|---|
| `firmware/mega_controller/platformio.ini` | one environment `megaatmega2560`, framework Arduino, monitor speed 115200 |
| `firmware/mega_controller/src/main.cpp` | motors, arm servos, BNO085, battery divider, MTF-02P, E-stop, watchdog, frames |
| `firmware/mega_controller/include/config.h` | pin map and every option (section 5) |
| `firmware/mega_controller/include/geometry_gen.h` | GENERATED track width and wheel radius. Do not edit by hand |
| `firmware/mega_controller/include/protocol.h` | frame build, checksum, resynchronising parser |
| `firmware/mega_controller/include/micolink.h` | MTF-02P MicoLink parser |
| `firmware/mega_controller/test/host_protocol.cpp` | host test program, compiled with g++ by the pytest |

The old ESP32 code is archived in `archive/esp32/`. Do not use it.

## 2. Toolchain

The repo uses PlatformIO (`pio`), NOT `arduino-cli` and not the Arduino IDE. The firmware README says `pio run`. The `platformio.ini` has the board and the libraries, so PlatformIO downloads the AVR toolchain and the libraries itself on the first build (needs internet once).

Install `pio`: the repo has no install line. Standard ways (**ASSUMED**, not run today): `pipx install platformio`, or `pip install platformio` inside a venv, or the PlatformIO extension of VS Code. On the owner's PC `pio --version` prints `PlatformIO Core, version 6.2.0` (confirmed 2026-12-06). Do not use `sudo pip` on Ubuntu 24.04.

Libraries (from `lib_deps`, installed by `pio run`, nothing to do by hand):

| Library | Version | Use |
|---|---|---|
| `sparkfun/SparkFun BNO080 Cortex Based IMU` | `^1.1.12` | BNO085 on I2C |
| `arduino-libraries/Servo` | `^1.2.2` | arm servos (takes Timer5) |

`Wire` and the AVR core come with the framework. Build flag: `-Wall`.

On the Pi you do not need PlatformIO. Flash from any PC (`docs/real_rover/DEPLOY.md` section 5). To flash from the Pi anyway, install `pio` there (**ASSUMED**).

## 3. Build

```bash
cd firmware/mega_controller
pio run
```

* Expected: build SUCCESS, no warnings, RAM 15.7 % (1290 of 8192 bytes), flash 7.6 % (19396 of 253952 bytes). Observed with `pio run` on the development PC on 2026-12-06 (PlatformIO Core 6.2.0, 0 warnings in the log). Compile size only: stack use at run time is not measured.
* Targets: `pio run -t clean` removes the build.
* The first build downloads packages. `~/.platformio` fills up (size not documented).

## 4. Flash

1. Stop everything that holds the serial port: `serial_bridge_node` (`bench.launch.py`, `rover_bringup.launch.py`), a serial monitor, any script. The bridge retries the port every 2 s and would take it back.
2. Motor battery OFF (wheels cannot turn during a reset). Mega on USB.
3. Flash:

```bash
cd firmware/mega_controller
pio run -t upload                                   # PlatformIO finds the port
pio run -t upload --upload-port /dev/ttyMEGA        # or name it (needs the udev rule)
```

* Permission denied on the port: the user is not in `dialout` (see the Pi setup, section 7).
* The default upload protocol of `megaatmega2560` (Arduino `wiring`, 115200 baud) is used. The repo sets no `upload_protocol` (**ASSUMED**: fine for an original Mega and for CH340 clones with the standard bootloader).
* A Mega resets when a program opens its serial port (DTR auto-reset). **ASSUMED** standard Arduino behaviour, not tested here: expect a short pause after the bridge starts. The Mega boots into a "no command yet" state and needs a first valid `0x10` frame before it drives.

## 5. `config.h` options that matter

Edit `include/config.h`, then build and flash again. Options with `#ifndef` can also be set with `build_flags = -D...` in `platformio.ini` (the comment in `config.h` says so).

| Option | Default | What it does | When to change it |
|---|---|---|---|
| `PIN_*` | see [wiring](WIRING_HARNESS.md) section 2 | pin map. PROPOSED, not verified | only if the wiring differs. Keep PWM off pins 44 to 46, 4, 13 |
| `PWM_TOP` | 400 | 20 kHz = 16 MHz / (2 x 400) | do not change. MD20Amp limit is 20 kHz (RMCS-2313 manual and MD20A data sheet; board page not found: UNVERIFIED) |
| `BATTERY_DIVIDER_RATIO` | 4.0 (placeholder) | battery volts = ADC volts x ratio | set to the measured ratio (bring-up guide section 2.3) |
| `grip_sensor_v_per_a` (robot_geometry.yaml -> geometry_gen.h) | 0.185 | grip current scale (ACS712-05B); the 0 A zero is measured at boot, no sensor = NaN | arm only. Sensor not bought |
| `ARM_HAS_WRIST` | 0 | 1 = also use pin 25 | real arm has no wrist: leave 0 |
| `IMU_USE_GAME_ROTATION_VECTOR` | 0 | 0 = full fusion with the magnetometer, 1 = game rotation vector | try 1 only if the heading jumps near steel (tuning guide section 4) |
| `BNO_ADDR_PRIMARY` / `_ALTERNATE` | 0x4A / 0x4B | both tried at start | |
| `IMU_REINIT_MS`, `IMU_REINIT_PERIOD_MS` | 500, 1000 | restart the BNO085 after silence | |
| `IMU_STALE_MS` | 100 | no `0x20` frame after this much silence | |
| `MICOLINK_ENABLE` | 1 | MTF-02P parser on `Serial1` | set 0 if no flow sensor is fitted |
| `MICOLINK_BAUD` | 115200 | `Serial1` baud (**ASSUMED**: reseller page) | set to the scope-checked value |
| `MICOLINK_FWD_MIN_MS` | 40 | at most 25 Hz of frame `0x04` | |
| `ESTOP_ACTIVE_LEVEL` | HIGH | NC switch open = E-stop | do not invert: a cut wire must be an E-stop |
| `ESTOP_RELEASE_DEBOUNCE_MS` | 50 | pin must read healthy this long | |
| `WATCHDOG_TIMEOUT_MS` | 500 | motors stop 500 ms after the last `0x10` | do not raise |
| `MOTOR_ACCEL_SLEW_PER_S` / `MOTOR_DECEL_SLEW_PER_S` | 1.0 / 2.0 | duty change per second: speeding up 0 to full in 1.0 s, slowing down full to 0 in 0.5 s (2026-12-17). The E-stop and the watchdog cut at once | |
| `MOTOR_MIN_DUTY` | 0.0 | static-friction deadband (not measured) | measure on the bench (tuning guide section 3) |
| `SERVO_MIN_US`, `SERVO_MAX_US` | 500, 2500 | servo pulse range | arm only |
| `USE_HW_WDT` (in `main.cpp`) | 0 | AVR hardware watchdog (250 ms) | keep 0. Many bootloaders boot-loop with it on |

Geometry (track width, wheel radius): these come from `src/igvc_description/config/robot_geometry.yaml`. Do not edit `geometry_gen.h`. Edit the yaml, then:

```bash
python3 tools/geometry/gen_firmware_geometry.py          # rewrites geometry_gen.h
python3 tools/geometry/gen_firmware_geometry.py --check  # exit 1 if the header is out of date
cd firmware/mega_controller && pio run && pio run -t upload
```

Motor model constants: `V_FULL_DUTY_M_S` = 0.74 m/s at 100 % duty on a nominal 12 V (60 RPM, 0.09 m radius, `MOTOR_SPEED_GAIN` 1.31, `config.h`). The Mega does NOT compensate for the battery voltage: the Pi motor model does.

## 6. Host tests (no board)

```bash
python3 -m pytest -q tests/test_mega_firmware_protocol.py tests/test_micolink_flow.py
```

They compile `protocol.h` and `micolink.h` with `g++` and compare the bytes with the Python bridge. They need `g++` (`sudo apt install g++`). They do not prove anything about the board.

## 7. Confirm the link on the Pi

The Mega sends BINARY frames. A serial monitor shows garbage. Do not judge the link from a monitor. Use the bridge.

1. Close the monitor. Mega on USB, Pi side:

```bash
ls -l /dev/ttyMEGA
python3 tools/real/check_serial_ports.py        # real-rover branch
ros2 launch tools/bringup/bench.launch.py       # starts serial_bridge_node and the LiDAR driver only
```

2. Look for the log line `Connected to Arduino Mega on /dev/ttyMEGA`. A line `Could not open Arduino Mega port ... (retrying every 2 s)` means cable, group or udev.
3. In a second terminal:

```bash
ros2 topic hz /encoder_state                    # about 50 Hz
ros2 topic echo /encoder_state --once           # ticks all 0, seq rising, estop true or false
ros2 topic hz /imu/data                         # about 100 Hz (a 2026-11-29 commit message claims 50 to 70 Hz on a board; unverified)
ros2 topic echo /battery_voltage --once         # compare with a multimeter
```

* `/encoder_state` is the proof that frames `0x01` arrive. Its `ticks` are always 0 (no encoders). `seq` must rise.
* `estop` stays `true` if pin 30 is open (no switch). On the bench jumper pin 30 to GND.
* No `/imu/data`: BNO085 wiring (pins 20, 21, address 0x4A or 0x4B, 5 V tolerance). The Mega sends no `0x20` frame while the BNO085 is silent for more than 100 ms.
* `/vo_speed` needs `enable_flow_vo: true` in a params copy (bring-up guide section 4.3). It is silent by default.

## 8. Not confirmed

* A flash and a boot on a real Mega (and on a CH340 clone).
* 20 kHz on pins 5, 2, 6, 7 (scope), the 500 ms watchdog, the E-stop, servo motion, BNO085 on 5 V, the divider ratio, the grip current scale (firmware README list).
* The host tests: `python3 -m pytest -q tests/test_mega_firmware_protocol.py tests/test_micolink_flow.py` gave `24 passed` on 2026-12-06 (doc audit, development PC). That proves the frame layer on the host, not the board.
* The install method for `pio`.
