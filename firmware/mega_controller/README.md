# Arduino Mega 2560 low-level controller

One Mega is the only low-level board (decision 2026-11-27; the old ESP32 code is in `archive/esp32/`): motors, arm servos, BNO085 IMU and battery voltage over ONE USB-Serial link
(`/dev/ttyMEGA`, 115200 8N1). Protocol: `docs/mega_protocol.md` section 4. Pi side: `serial_bridge_node` (`port:=/dev/ttyMEGA`).

## Build and flash
```bash
cd firmware/mega_controller && pio run                 # compile (RAM 15.7 %, flash 7.6 % on 2026-12-06)
pio run -t upload                                      # flash the board on USB
```

## What is verified (no board needed)
* Compiles without warnings for `megaatmega2560` (`pio run`, 2026-12-06: RAM 15.7 % = 1290 of 8192 bytes, flash 7.6 %; compile-time size only, the stack depth at run time is not measured).
* `include/protocol.h` (the frame layer: build, checksum, resynchronising parser) is compiled with g++ and tested against the Python
  bridge in `tests/test_mega_firmware_protocol.py`: identical bytes both ways, and a good frame behind noise is never lost.
* The host tests (`tests/test_mega_firmware_protocol.py`, `tests/test_micolink_flow.py`) gave `24 passed` on 2026-12-06.
* The Pi side (`serial_bridge_node`) is tested with a pseudo-terminal in `tests/test_serial_bridge_single_port.py`.

* `include/micolink.h` (MicoLink parser for the MTF-02P, forwarded as frame `0x04` from USART1 / Serial1 pin 19) is compiled with g++ and tested in `tests/test_micolink_flow.py`.
* `include/arm_ramp.h` (arm ramp, waypoint queue, position ESTIMATE, gripper ramp and back-off; 2026-12-23) is compiled with g++ and
  checked step for step against its Python mirror `src/igvc_simulation/igvc_simulation/arm_ramp.py` (used by the simulator) in
  `tests/test_arm_ramp.py`. Frames `0x02` v2 (34 B) and `0x13` ArmConfig: `docs/mega_protocol.md` 2.2, 2.4, 2.6.
  Build 2026-12-23: RAM 709 B of 8192 (was 504 B), flash 12044 B.

## What is NOT verified (needs the wired board)
Arm: that the RKI-1248 servos keep up with the ramp under load (the estimate assumes they do), the pulse calibration per joint
(`arm_servo_zero_us`, `arm_servo_dir` in `robot_geometry.yaml`), the gripper open / close pulses and back-off, the grip current sensor
(not bought; the boot zero check marks it absent).

MTF-02P: baud (`MICOLINK_BAUD`, 115200 is a guess), 3.3 V to 5 V level shifter on RX1, byte order, `flow_status` meaning, axis signs.
Pin map (`include/config.h` is PROPOSED), real 20 kHz PWM on Timer3/Timer4, the 500 ms watchdog, E-stop on pin 30, servo motion,
BNO085 on 5 V I2C (check the breakout's logic level), battery divider ratio (`BATTERY_DIVIDER_RATIO` is a placeholder), grip-current
scaling, and how often TX frames are skipped at the 55 % link load. The AVR hardware watchdog is off (`USE_HW_WDT`); enable it only after
checking that your bootloader clears it after reset.

## Design notes
* Open loop, no encoders: duty = wheel speed / 0.74 m/s (full duty, V_FULL_DUTY_M_S in config.h: 60 RPM, 0.09 m wheel, measured motor gain, nominal 12 V). The Mega does NOT compensate for battery
  voltage; the Pi motor model (`speed_fusion.py`) scales by V_batt / V_nom, so doing it here too would count it twice.
* Each side has one PWM pin and one DIR pin, going to ONE Rhino MD20Amp driver (2 drivers, one per side, owner decision 2026-12-17; the 3 motors of a side run in parallel on it). Pins (`config.h`): PWM left 5, DIR left 2, PWM right 6, DIR right 7. All motors on a side get the same duty. The drivers' `SLP` pins take the E-stop (**UNVERIFIED**). The 6 BTS7960 modules are spare. Keep motor PWM off pins 44-46 (Servo library uses Timer5) and 4/13 (Timer0 = millis).
* `TRACK_WIDTH` and `WHEEL_RADIUS` in `config.h` must equal the values in `src/igvc_bringup/config` (the mech team's numbers go in one place,
  see archive/2026-12-06/docs/PLAN_NEXT_PHASE.md Phase H).
