# Archived: ESP32 low-level boards (removed 2026-12-04)

The rover uses ONE Arduino Mega 2560 as its only low-level board (decision 2026-11-27, firmware in
`firmware/mega_controller/`, protocol in `docs/mega_protocol.md`). Everything for the old ESP32 boards was moved here on
2026-12-04. Nothing in this folder is built, launched, tested or maintained.

| Path here | Was | What it was |
| :--- | :--- | :--- |
| `firmware/esp32_motor_controller/` | `firmware/esp32_motor_controller/` | Motor board: BTS7960 LEDC PWM, encoders, 500 ms watchdog, E-stop |
| `firmware/esp32_arm_controller/` | `firmware/esp32_arm_controller/` | Arm board: servos, grip current |
| `firmware/esp32_imu_bridge/` | `firmware/esp32_imu_bridge/` | BNO085 I2C-to-UART bridge |
| `docs/esp32_protocol.md` | `docs/esp32_protocol.md` | The protocol text as it was (ESP32 + Mega); the live copy is `docs/mega_protocol.md` |
| `tools/scaffold_workspace.py` | `tools/scaffold_workspace.py` | Old one-shot generator of the workspace and the ESP32 firmware |
| `tools/test_bench_serial.py` | `tools/bringup/test_bench_serial.py` | Wheels-off bench test of the ESP32 motor board (encoder signs, watchdog) |
| `udev/esp32-boards.rules` | entries in `tools/99-igvc-rover.rules`, `tools/bringup/99-igvc-rover.rules` | `/dev/ttyESP32_*`, `/dev/esp32_*` aliases |

Also removed from the live code on 2026-12-04 (see git history):
- `serial_bridge_node`: the three-port mode (`motor_port`, `arm_port`, `imu_port`, `single_port`). It now opens only `port`
  (default `/dev/ttyMEGA`).
- `simulated_esp32_bridge` was renamed `simulated_mega_bridge` (same behaviour).
- `tools/validation/validate_workspace.py`: the ESP32 firmware checks were replaced by an Arduino Mega firmware check.
- `rover_params.yaml`: the ESP32 onboard PID gains and the ESP32 port names.

Older notes in `docs/` (HANDOVER, UPDATES, audits, briefs) still mention ESP32 as history; they were not rewritten.
