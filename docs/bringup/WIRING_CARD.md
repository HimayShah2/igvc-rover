# Wiring card: 6 BTS7960 modules, E-stop, sensors (print on one page)

> **CHANGE 2026-12-15: BNO085 and MTF-02P go to the Raspberry Pi, not the Mega.** BNO085: Pi pin 3 (SDA), pin 5 (SCL), 3.3 V (pin 1), GND (pin 9), address 0x4A. MTF-02P: sensor TX -> Pi pin 10 (RXD), GND -> Pi pin 6, supply per its datasheet, `/dev/ttyAMA0`, no level shifter. The two sensor rows below (Mega pins 19, 20, 21) are SUPERSEDED: leave Mega pins 18 to 21 open. The ultrasonics (27 to 45) and the motors stay on the Mega. NOT bench-verified; figures and netlist are not regenerated yet.

Full text and the reasons: [WIRING_HARNESS.md](WIRING_HARNESS.md). Every net with every endpoint: [WIRING_NETLIST.md](WIRING_NETLIST.md). Figures: 10 (power, drive, E-stop), 14 (Mega, sensors), 7 (E-stop). Colours are **ASSUMED**. Left = +y, front = +x. Power OFF and fuses OUT until the procedure says so. NEVER swap the PWM wires. A wheel that runs backwards: swap `M+` / `M-` of that motor in its motor-side plug (solder the plug AFTER the direction test). Nothing here was bench tested.

| Module | Side / place | Wheel | Mega pins (RPWM / LPWM) | H lead | P lead (10 A + XT60) | M lead (XT60) |
|---|---|---|---|---|---|---|
| L1 | left front | `wheel_fl` | 5 / 2 | H-L | P-L1 | M-L1 |
| L2 | left middle | `wheel_ml` | 5 / 2 | H-L | P-L2 | M-L2 |
| L3 | left rear | `wheel_rl` | 5 / 2 | H-L | P-L3 | M-L3 |
| R1 | right front | `wheel_fr` | 6 / 7 | H-R | P-R1 | M-R1 |
| R2 | right middle | `wheel_mr` | 6 / 7 | H-R | P-R2 | M-R2 |
| R3 | right rear | `wheel_rr` | 6 / 7 | H-R | P-R3 | M-R3 |

| Module pin | Wire colour | To |
|---|---|---|
| `RPWM` | green | Mega pin 5 (left) / 6 (right) |
| `LPWM` | blue | Mega pin 2 (left) / 7 (right) |
| `VCC` | orange | net `5V-LOG` (logic buck, NOT the Mega 5V pin). Not switched by the E-stop |
| `R_EN`, `L_EN` | yellow (one wire, join at the header) | net `EN-ESTOP` (through the E-stop switch) |
| `R_IS`, `L_IS` | none | open |
| `GND` | black | Mega GND |
| `B+` | red | BUS+ bar, through the 10 A fuse and the power-lead XT60 |
| `B-` | black | star ground stud, through the other pole of the same XT60 |
| `M+`, `M-` | red, black | motor, through the motor-lead XT60 (`M+` on the `+` pole) |

| Lead | Wires | Connector | Gauge |
|---|---|---|---|
| H-L, H-R | green, blue, black, orange, yellow (5 wires, splits to 3 modules) | Dupont, WAGO 221 | ND |
| P-L1 to P-R3 | red + black twin, 10 A inline fuse at the bar end | XT60 pair: female on the bus side, male on the module (**ASSUMED** rule) | 14 AWG |
| M-L1 to M-R3 | red + black, twisted, 0.1 uF at the motor | XT60 pair: female on the module side, male on the motor side | 14 AWG |

**12 XT60 pairs** (6 power leads + 6 motor leads) + 1 XT90-S at the battery. The BOM buys 14 pairs.

**E-stop (hardware, no relay):** `5V-LOG` -> switch `COM` -> switch `NC` -> net `EN-ESTOP` -> `R_EN` and `L_EN` of all 6 modules. 10 k from `EN-ESTOP` to GND (R_PD). `EN-ESTOP` -> 10 k (R_B) -> base of NPN Q1; Q1 emitter GND; Q1 collector -> Mega pin 30. Healthy: `EN-ESTOP` 5 V, pin 30 LOW. Pressed, wire cut or buck dead: `EN-ESTOP` below 0.8 V (**UNVERIFIED**), pin 30 HIGH, motors COAST. No brake, battery power stays live. Bench with no E-stop: jumper pin 30 to GND.

**Sensors (Figure 14).**

| Sensor | Mega pins | Power | Note |
|---|---|---|---|
| Ultrasonic front-left (TRIG / ECHO) | 27 / 29 | `5V-SENS` (Mega 5V pin) | **ASSUMED** 5 V HC-SR04 class |
| Ultrasonic front-right | 31 / 33 | same | |
| Ultrasonic rear-left | 35 / 37 | same | |
| Ultrasonic rear-right | 39 / 41 | same | |
| Ultrasonic rear-centre | 43 / 45 | same | |
| BNO085 (I2C 0x4A) | SUPERSEDED, now on the Pi: pins 3 / 5. Old: Mega 20 (SDA), 21 (SCL) through the 3.3/5 V shifter | `VIN` from Mega 3V3 pin | breakout type UNKNOWN |
| MTF-02P (UART 115200) | SUPERSEDED, now on the Pi: TX -> pin 10. Old: TX -> shifter -> 19 (RX1). Pin 18 and sensor RX open | 5 V from `5V-SENS` | pin order: read the label |
| Battery divider 30 k / 10 k + 100 nF | A1 | from BUS+ bar | bottom resistor to Mega GND (**ASSUMED**) |

| Fuse / limit | Value |
|---|---|
| Per module | 10 A (owner), slow-blow recommended. Motor 7.5 A max load, stall NOT stated |
| Main | 30 A first choice, size OPEN. 6 x 7.5 A = 45 A > 36 A (3C) |
| Logic buck input | 2 A (**ASSUMED**) |
| Logic buck output | 5.0 V (**ASSUMED**), set and meter before connecting |
| Mega 5 V pin load | about 0.18 A estimated (limit 0.5 A USB). Mega 3V3 pin: 50 mA (**ASSUMED**) |
| Pack | 12.8 V nominal, 14.6 V full |

Pi 5: own 4-cell battery shield. Model: ____________  Shield checked 5.1 V at load: ____ V.
Ground: Pi 0 V -> USB -> Mega GND -> module GND -> `B-` -> star stud. NO second ground wire between the two batteries.

| Step | Check | Result |
|---|---|---|
| 1 | Labels on both ends of all leads; modules marked L1 to R3 | |
| 2 | Battery + to star stud: open. BUS+ bar to star: open | |
| 3 | Each `B+` to its fuse holder, each `B-` to the stud, `B+` to `B-` open | |
| 4 | Green / blue / black of H-L and H-R reach 3 modules and the right Mega pin / GND; no shorts | |
| 5 | Orange reaches 6 x `VCC`, switch `COM` and the logic buck; yellow reaches 12 enable pins, switch `NC`, R_PD, R_B. Neither touches the Mega 5V pin. Yellow to orange: closed with switch released, open pressed | |
| 6 | Module `GND` to `B-` of the same module: closed (ASSUMED tie). `5V-SENS` to `5V-LOG`: open | |
| 7 | Logic buck 5.0 V measured. Logic current: ______ mA. `EN-ESTOP` 5 V released, below 0.8 V pressed. Pin 30 LOW released, HIGH pressed | |
| 8 | PWM at module header, 3 modules on one pin: 20 kHz, clean (fan-out check) | |
| 9 | BUS+ bar 12.2 to 13.2 V. `5V-SENS` 5 V, `3V3` 3.3 V | |
| 10 | One module at a time (fuse in): wheel turns forward. L1 L2 L3 R1 R2 R3 | |
| 11 | Per-side tests: both fwd, both back, right only, left only, spin left. Then solder the motor-side plugs | |
| 12 | E-stop: all wheels stop driving at once (coast); latched; Pi and Mega stay on; cut yellow wire and cut buck input also stop all wheels; 500 ms watchdog | |
| 13 | Ultrasonic, BNO085, MTF-02P: data on the Pi (bring-up guide) | |

Teleop test commands (10 Hz, wheels in the air): forward `{linear: {x: 0.1}}`, backward `{linear: {x: -0.1}}`, right only `{linear: {x: 0.1}, angular: {z: 0.306}}`, left only `{linear: {x: 0.1}, angular: {z: -0.306}}`.

Signed: ____________  Date: ____________
