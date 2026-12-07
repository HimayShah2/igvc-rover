# Wiring and Harness Guide

GUJCOST Robofest 6.0 rover. Raspberry Pi 5 + one Arduino Mega 2560. This guide holds the full wiring schematic, the Mega pin-out, the cable table, the ground plan and the USB plan.

**Status.** Nothing here was wired or measured. Every pin comes from `firmware/mega_controller/include/config.h` (marked PROPOSED, not bench verified). Every value that no repo file confirms is marked **ASSUMED**.

**Which source wins.** The firmware config wins over the old ESP32-era wiring guide (archived: `archive/2026-12-06/docs/wiring_guide.md`). Do not wire from the archived guide. Section 6 lists every difference.

Related: [guide index](README.md), [bring-up guide](BRINGUP_GUIDE.md) (power-on tests), [firmware setup](SETUP_FIRMWARE.md).

## 1. Full wiring schematic

![Figure 10: full wiring schematic](diagrams/10_full_wiring_schematic.svg)

*Figure 10. Wires with the same net name are connected (`L_RPWM`, `L_LPWM`, `R_RPWM`, `R_LPWM`, `5V`, `GND`). Dashed boxes are ASSUMED wiring, parts not bought, or parts that are off in the PoC.*

How to read it:
* Thick line = battery or buck power. Thin line = signal. Grey line = USB.
* The arm servos and their rail are drawn, but the PoC runs without the arm (owner decision, `arm_enabled` false). Leave the servo buck unconnected for the PoC.
* The E-stop relay cuts only the drive rail. The Pi, the Mega and the sensors stay powered (`docs/BOM_FINAL.md` section 7.1). The relay wiring is **ASSUMED**: see section 5.

## 2. Mega pin-out

![Figure 11: Mega pin-out](diagrams/11_mega_pinout.svg)

*Figure 11. Every pin the firmware uses, from `config.h` and `main.cpp`.*

| Pin | Direction | Function | Firmware name | Notes |
|---|---|---|---|---|
| 0, 1 | both | USB link to the Pi | `Serial` | 115200 8N1. Not a wiring point: the USB-B jack |
| 2 | out | Left side LPWM | `PIN_LEFT_PWM_L` | OC3B, 20 kHz |
| 5 | out | Left side RPWM | `PIN_LEFT_PWM_R` | OC3A, 20 kHz |
| 6 | out | Right side RPWM | `PIN_RIGHT_PWM_R` | OC4A, 20 kHz |
| 7 | out | Right side LPWM | `PIN_RIGHT_PWM_L` | OC4B, 20 kHz |
| 18 (TX1) | out | MTF-02P RX | `Serial1` | NOT connected. The firmware does not need it |
| 19 (RX1) | in | MTF-02P TX | `Serial1` | Through a level shifter. Baud `MICOLINK_BAUD` 115200 (**ASSUMED**, reseller page) |
| 20 (SDA) | both | BNO085 SDA | `Wire` | 100 kHz, address 0x4A, then 0x4B |
| 21 (SCL) | out | BNO085 SCL | `Wire` | |
| 22 | out | Servo waist | `PIN_SERVO_WAIST` | Arm, off in the PoC |
| 23 | out | Servo shoulder | `PIN_SERVO_SHOULDER` | |
| 24 | out | Servo elbow | `PIN_SERVO_ELBOW` | |
| 25 | out | Servo wrist | `PIN_SERVO_WRIST` | Only with `ARM_HAS_WRIST 1`. The real arm has no wrist: leave open |
| 26 | out | Servo gripper | `PIN_SERVO_GRIPPER` | |
| 30 | in | E-stop loop | `PIN_ESTOP` | `INPUT_PULLUP`. NC switch to GND. HIGH = E-stop |
| A0 | in | Grip current | `PIN_GRIP_CURRENT_ADC` | ACS712-class sensor, 2 A per V (UNVERIFIED). Not bought |
| A1 | in | Battery voltage | `PIN_BATTERY_ADC` | Divider ratio 4.0 (placeholder) |
| 5V, GND | | Logic supply | | Feeds BTS7960 `VCC`, `R_EN`, `L_EN` (**ASSUMED**: the repo does not name the 5 V source) |

Rules from `config.h` (do not break them when you re-wire):
* Keep motor PWM off pins 44 to 46 (Servo library, Timer5) and off pins 4 and 13 (Timer0, `millis()`).
* Mega pins are 5 V logic and drive signal inputs only. Never power a load from a pin.
* Pins 14 to 17 are free (USART3 and USART2).

## 3. Cable and connector table

Sources: gauges and fuses from `docs/BOM_FINAL.md` section 4 (also used in `BRINGUP_GUIDE.md` section 2.1). Connectors from `docs/BOM_FINAL.md` section 7 and `docs/INVENTORY_FINAL.md`. The only documented wire colour is red and black for 12 AWG and 14 AWG silicone (BOM section 7.1). Every other colour below is **ASSUMED**: choose a colour code and write it on the harness.

"ND" = not documented in the repo. Signal wire gauge is ND for the new design. The old guide (ESP32 era) named 24 to 26 AWG shielded ribbon for signals; use that only as an **ASSUMED** starting point.

### 3.1 Power cables

| ID | From | To | Signal | Gauge | Connector | Colour |
|---|---|---|---|---|---|---|
| P1 | Battery + | Main fuse 30 A (via XT90-S) | +12.8 V | 12 AWG | XT90-S anti-spark (battery in) | red |
| P2 | Main fuse | Master switch, then main bus | +12.8 V | 12 AWG | ring terminals or ferrules | red |
| P3 | Battery - | Star ground stud | 0 V | 12 AWG | ring terminal | black |
| P4 | Main bus | E-stop relay contacts, then drive rail | +12.8 V | 12 AWG (**ASSUMED**) | XT60 pair or terminals (ND) | red |
| P5 | Drive rail | Fuse 15 A, then BTS7960 `B+` (4 modules) | +12.8 V | 14 AWG | XT60 pairs (6 bought, use per branch) | red |
| P6 | BTS7960 `B-` (4 modules) | Star ground stud | 0 V | 14 AWG | ring terminal | black |
| P7 | BTS7960 `M+` / `M-` (4 modules) | Motors (6) | motor drive | 14 AWG | ND | red / black, twisted pair |
| P8 | Main bus | Fuse 7.5 A, then Pi buck input | +12.8 V | 16 AWG | XT60 pair (**ASSUMED**) | red |
| P9 | Pi buck output | Raspberry Pi 5 V pins | +5.1 V | 18 AWG | ND (Pi 5 V pins) | red / black (**ASSUMED**) |
| P10 | Main bus | Fuse 10 A, then servo buck input | +12.8 V | 16 AWG | XT60 pair (**ASSUMED**) | red |
| P11 | Servo buck output (+2200 uF) | Servos (5) | +6.0 to 7.4 V | 14 AWG | ND | red / black (**ASSUMED**) |
| P12 | Bus | Divider top resistor R1 (30 k) | +12.8 V sense | ND | ND | ASSUMED |
| P13 | E-stop switch (second contact block) | Relay coil, return to star stud | 12 V coil | ND | ND | **ASSUMED** (section 5) |

Fuse block: the BOM lists one 6-way blade fuse block with LED. Fuses: 4 x 15 A + 7.5 A + 10 A = 6 branch fuses, which fill the 6-way block. The 30 A main fuse has its own inline holder (BOM "Main fuse + inline holder").

### 3.2 Signal cables

| ID | From | To | Signal | Gauge | Connector | Colour |
|---|---|---|---|---|---|---|
| S1 | Mega pin 5 | BTS7960 modules 1, 2 `RPWM` | `L_RPWM` 20 kHz | ND | Dupont, or the Mega screw-terminal shield | ASSUMED |
| S2 | Mega pin 2 | BTS7960 modules 1, 2 `LPWM` | `L_LPWM` 20 kHz | ND | same | ASSUMED |
| S3 | Mega pin 6 | BTS7960 modules 3, 4 `RPWM` | `R_RPWM` 20 kHz | ND | same | ASSUMED |
| S4 | Mega pin 7 | BTS7960 modules 3, 4 `LPWM` | `R_LPWM` 20 kHz | ND | same | ASSUMED |
| S5 | Mega 5V | BTS7960 `VCC`, `R_EN`, `L_EN` (4 modules) | 5 V logic | ND | WAGO 221 or shield | ASSUMED |
| S6 | Mega GND | BTS7960 logic `GND` (4 modules) | 0 V | ND | WAGO 221 or shield | ASSUMED |
| S7 | Mega pin 30 | E-stop NC switch, then Mega GND | E-stop loop | ND | screw terminal | ASSUMED |
| S8 | Mega pins 20, 21 | BNO085 SDA, SCL | I2C 100 kHz | ND | JST-SH 1 mm 4-pin lead (Qwiic) | ASSUMED |
| S9 | Mega 5V, GND | BNO085 VIN, GND | power | ND | same lead | ASSUMED (breakout power pin) |
| S10 | MTF-02P TX | Level shifter LV side, then Mega pin 19 | UART 115200 | ND | JST-SH SH1.0-4P lead | ASSUMED (pin order: read the sensor label) |
| S11 | 5 V source | MTF-02P 5 V, GND | power 40 mA | ND | same lead | **ASSUMED** source (Mega 5V pin) |
| S12 | Divider mid-point | Mega A1 | 0 to 3.65 V | ND | solder or terminal | ASSUMED |
| S13 | Grip current sensor | Mega A0 | analog | ND | ND | not bought, arm off |
| S14 | Mega pins 22, 23, 24, 26 | Servo signal wires | 50 Hz servo | ND | servo 3-pin header | servo colours (ND) |

### 3.3 USB cables

| ID | From | To | Signal | Cable | Connector | Colour |
|---|---|---|---|---|---|---|
| U1 | Mega USB-B | Pi USB-A | `/dev/ttyMEGA`, 115200 8N1, powers the Mega | USB A-B + ferrite (BOM) | USB | ND |
| U2 | RPLiDAR | Pi USB-A | `/dev/ttyRPLIDAR`, 460800 (C1, R2) | USB cable of the LiDAR | USB | ND |
| U3 | USB webcam (optional) | Pi USB-A | `/camera/image_raw` needs a driver node | webcam cable | USB | ND |
| U3b | USB webcam for the DOWNWARD camera (optional, `down_camera:=true`) | Pi USB-A | `/dev/video_down` (udev alias per USB port, not written yet), `/camera_down/image_raw` by `v4l2_camera` | webcam cable | USB | ND |
| U4 | Gamepad (teleop only) | Pi USB-A | `joy` | gamepad cable | USB | ND |

## 4. Ground and return paths

![Figure 12: star ground](diagrams/12_ground_star.svg)

*Figure 12. One star ground stud near the battery minus. Power returns on the left, logic returns on the right.*

* One brass stud or 60 A bus bar next to the battery minus (BOM section 7.1 lists 2 bus bars / stud). Every return meets there.
* The USB cable joins Pi 0 V and Mega GND a second way. Keep the heavy motor return away from it: it goes `B-` to the stud only.
* The divider bottom leg goes to star ground in Figure 3. A return to the Mega GND pin is an alternative: **ASSUMED**, not decided. Pick one and write it on the harness.
* Noise rules (from the archived ESP32-era guide, section 4; the rules still hold): 0.1 uF across each motor, twisted motor leads, signal and I2C wires 5 cm from motor leads.

## 5. E-stop wiring (open item)

* Signal loop: Mega pin 30, NC mushroom switch, GND (firmware). Healthy = closed.
* Drive-rail relay (BOM): one SPST automotive relay, 40 to 80 A, in the +12.8 V feed of the drive rail. INVENTORY lists two SRA-12VDC-CL 20 A relays instead (per side). Which one is used is **ASSUMED**: not decided.
* One switch contact cannot do both jobs (Figure 7). Use a 2-pole switch block, or a relay with a 5 V signal side. INVENTORY lists a 16 mm latching 3-pin switch that is rated as a signal switch only.
* Old guide: the E-stop sat inline on the main feed and cut everything, including the Pi. The BOM design keeps the Pi up. Follow the BOM.

## 6. Differences from the archived wiring guide (ESP32 design)

Rule used: the firmware config wins. The old guide is archived (`archive/2026-12-06/docs/wiring_guide.md`) and is not edited.

| Item | Old wiring guide | Firmware / current docs (followed) |
|---|---|---|
| Controller | ESP32 boards (GPIO) | One Arduino Mega 2560 |
| Left PWM | GPIO 18 (RPWM), 19 (LPWM) | pins 5 (RPWM), 2 (LPWM) |
| Right PWM | GPIO 22 (RPWM), 23 (LPWM) | pins 6 (RPWM), 7 (LPWM) |
| Encoders | GPIO 35, 36, 39, 32 | none. Pins are not used. No wheel encoders |
| Servo pins | GPIO 25, 26, 27, 14, 12 (5 servos, wrist) | pins 22, 23, 24, 26 (25 unused: no wrist) |
| E-stop pin | GPIO 34, active low | pin 30, NC to GND, HIGH = E-stop |
| IMU I2C | GPIO 21 / 22, 3.3 V | pins 20 / 21, 5 V logic (level shifter if not tolerant) |
| Motors | 6x RMCS-5030, 4 A each | 6x Rhino IG32 (7.5 A max load each, stall not stated) |
| BTS7960 modules | 3 (dual) | 4 modules, 2 PWM pairs |
| Servos | 5x MG996R on 6.0 V | 5x RKI-1248 on 6.0 to 7.4 V, arm off in the PoC |
| Battery | 12.8 V 20 Ah | 12.8 V 12 Ah |
| Main fuse | 40 A | 30 A (BOM first choice; BOM section 4 now says a 50 deg climb (about 40 A modelled) needs more: size OPEN). Confirm |
| Servo buck fuse | 5 A | 10 A (BOM) |
| E-stop position | inline on the main feed, cuts everything | cuts the drive rail only (relay) |
| Pi supply | USB-PD port | 5 V pins from a 5.1 V buck (BOM) |
| Signal wire | 24 to 26 AWG shielded ribbon | not documented |

## 7. USB plan

![Figure 13: USB topology](diagrams/13_usb_topology.svg)

*Figure 13. Only the Mega and the RPLiDAR must be on USB. The BNO085 and the MTF-02P are not USB devices: they reach the Pi inside Mega frames.*

* udev rules (`tools/99-igvc-rover.rules`) give `/dev/ttyMEGA` and `/dev/ttyRPLIDAR`. See [Raspberry Pi setup](SETUP_RASPBERRY_PI.md).
* Which physical Pi port each device uses is **ASSUMED**: the repo does not say.
* A USB webcam adds load on the Pi USB bus. `CLAUDE.md` recommends the CSI camera for that reason. The second (downward) webcam adds a second load; mount it about 0.40 m ahead of `base_link`, 0.30 m high, tilted 35 degrees down (ASSUMED, see the [bring-up guide](BRINGUP_GUIDE.md) section 4.4a).

## 8. Wiring checks before power

Use steps (a) and (b) of the [bring-up guide](BRINGUP_GUIDE.md#10-step-by-step-bring-up-procedure). In short: no short between bus and star ground, each module `B+` has its 15 A fuse, no Mega pin touches the 12.8 V bus, pin 30 closes to GND with the switch released.

## 9. Not confirmed

* No pin was measured on a board. The Mega firmware is not bench verified.
* The 5 V source for the BTS7960 logic and the MTF-02P, the level-shifter reference, the E-stop relay wiring, the 2 + 1 motor split and every colour except red/black are **ASSUMED**.
* Wire gauge for signals and the motor connector type are not documented.
