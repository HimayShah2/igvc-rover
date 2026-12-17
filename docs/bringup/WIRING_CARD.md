# Wiring card: 2 MD20Amp drivers, E-stop, sensors (print on one page)

> **CHANGE 2026-12-17 (owner): 2 Rhino MD20Amp drivers (one per side, 3 motors in parallel on `MA` / `MB`) replace the 6 BTS7960 modules. No logic buck.** Board pinout, `SLP` function and DIP current limit are **UNVERIFIED** (exact MD20Amp page not found). The sensor rows below still show the older BNO085 / MTF-02P wiring: see the change note of 2026-12-15.

> **CHANGE 2026-12-15: BNO085 and MTF-02P go to the Raspberry Pi, not the Mega.** BNO085: Pi pin 3 (SDA), pin 5 (SCL), 3.3 V (pin 1), GND (pin 9), address 0x4A. MTF-02P: sensor TX -> Pi pin 10 (RXD), GND -> Pi pin 6, supply per its datasheet, `/dev/ttyAMA0`, no level shifter. The two sensor rows below (Mega pins 19, 20, 21) are SUPERSEDED: leave Mega pins 18 to 21 open. The ultrasonics (32 to 41) and the motors stay on the Mega. NOT bench-verified; figures and netlist are not regenerated yet.

Full text and the reasons: [WIRING_HARNESS.md](WIRING_HARNESS.md). Every net with every endpoint: [WIRING_NETLIST.md](WIRING_NETLIST.md). Figures: 10 (power, drive, E-stop), 14 (Mega, sensors), 7 (E-stop). Colours are **ASSUMED**. Left = +y, front = +x. Power OFF and fuses OUT until the procedure says so. NEVER swap the Mega wires. A side that runs backwards: swap `MA` / `MB` at that driver (a single wheel: swap its own motor leads; solder the plug AFTER the direction test). The driver has NO reverse-polarity protection: check `VCC` polarity before power. Nothing here was bench tested.

| Motor | Side / place | Wheel | Driver | Mega pins (PWM / DIR) | H lead | M lead (10 A fuse + XT60) |
|---|---|---|---|---|---|---|
| L1 | left front | `wheel_fl` | `DRV_L` | 5 / 2 | H-L | M-L1 |
| L2 | left middle | `wheel_ml` | `DRV_L` | 5 / 2 | H-L | M-L2 |
| L3 | left rear | `wheel_rl` | `DRV_L` | 5 / 2 | H-L | M-L3 |
| R1 | right front | `wheel_fr` | `DRV_R` | 6 / 7 | H-R | M-R1 |
| R2 | right middle | `wheel_mr` | `DRV_R` | 6 / 7 | H-R | M-R2 |
| R3 | right rear | `wheel_rr` | `DRV_R` | 6 / 7 | H-R | M-R3 |

| Driver pin | Wire colour | To |
|---|---|---|
| `PWM` | green | Mega pin 5 (left) / 6 (right), 20 kHz |
| `DIR` | blue | Mega pin 2 (left) / 7 (right). LOW = forward |
| `SLP` | yellow | net `EN-ESTOP` (through the E-stop switch). **UNVERIFIED** that the board has it |
| `5V` (output) | orange | LEFT driver only: E-stop switch `COM` (net `5V-DRV`). NOT the Mega 5V pin. Right driver: open |
| control `GND` | black | Mega GND |
| `VCC` (power) | red 12 AWG | BUS+ bar, through the driver fuse (30 A RECOMMENDED, owner decides) |
| `GND` (power) | black 12 AWG | star ground stud |
| `MA`, `MB` | red, black 12 AWG | junction blocks, then 14 AWG per motor: `MA` through its 10 A fuse, XT60 (`MA` on the `+` pole) |

| Lead | Wires | Connector | Gauge |
|---|---|---|---|
| H-L, H-R | green, blue, black, yellow (+ orange on H-L only) | Dupont or the board header (**UNVERIFIED**) | ND |
| P-L, P-R | red + black twin, driver fuse at the bar end | ring terminals, ferrules (no XT60) | 12 AWG |
| L-MA/MB, R-MA/MB | red + black, twisted, driver to junction blocks (25 A or more) | ferrules | 12 AWG |
| M-L1 to M-R3 | red + black, twisted, 10 A fuse on the `MA` lead, 0.1 uF at the motor | XT60 pair: female on the driver side, male on the motor side (**ASSUMED** rule) | 14 AWG |

**6 XT60 pairs** (motor leads) + 1 XT90-S at the battery. The BOM buys 14 pairs.

**E-stop (hardware, no relay):** `DRV_L` `5V` pin (`5V-DRV`) -> switch `COM` -> switch `NC` -> net `EN-ESTOP` -> `SLP` of BOTH drivers. 10 k from `EN-ESTOP` to GND (R_PD). `EN-ESTOP` -> 10 k (R_B) -> base of NPN Q1; Q1 emitter GND; Q1 collector -> Mega pin 30. Healthy: `EN-ESTOP` 5 V, pin 30 LOW. Pressed, wire cut or `DRV_L` unpowered: `EN-ESTOP` below 0.8 V (**UNVERIFIED**), pin 30 HIGH, drivers asleep (**UNVERIFIED**: motors free). Battery power stays live. **FALLBACK if the board has no `SLP` pin:** the E-stop opens the motor battery feed (relay or contactor, 40 A or more; owner decides). Bench with no E-stop: jumper pin 30 to GND.

**Sensors (Figure 14).**

| Sensor | Mega pins | Power | Note |
|---|---|---|---|
| Ultrasonic front-left (TRIG / ECHO) | 32 / 33 | `5V-SENS` (Mega 5V pin) | **ASSUMED** 5 V HC-SR04 class |
| Ultrasonic front-right | 34 / 35 | same | |
| Ultrasonic rear-left | 36 / 37 | same | |
| Ultrasonic rear-right | 38 / 39 | same | |
| Ultrasonic rear-centre | 40 / 41 | same | |
| BNO085 (I2C 0x4A) | SUPERSEDED, now on the Pi: pins 3 / 5. Old: Mega 20 (SDA), 21 (SCL) through the 3.3/5 V shifter | `VIN` from Mega 3V3 pin | breakout type UNKNOWN |
| MTF-02P (UART 115200) | SUPERSEDED, now on the Pi: TX -> pin 10. Old: TX -> shifter -> 19 (RX1). Pin 18 and sensor RX open | 5 V from `5V-SENS` | pin order: read the label |
| Battery divider 100 k / 33 k + 100 nF (ratio 4.0303, owner 2026-12-16) | A1 | from BUS+ bar | 33 k bottom resistor to Mega GND |

| Fuse / limit | Value |
|---|---|
| Per driver | 30 A RECOMMENDED (**ASSUMED**, owner decides) |
| Per motor lead | 10 A (owner), slow-blow recommended. Motor 7.5 A max load, stall NOT stated |
| Driver rating | 20 A continuous, 60 A peak. 3 x 7.5 A = 22.5 A at max load: RISK. DIP `S1`/`S2` limit: OFF/OFF 60 A, `S1` 40 A, both 16 A (**UNVERIFIED**) |
| Main | 30 A first choice, size OPEN. 6 x 7.5 A = 45 A > 36 A (3C) |
| Mega 5 V pin load | about 0.18 A estimated (limit 0.5 A USB). Mega 3V3 pin: 50 mA (**ASSUMED**) |
| Pack | 12.8 V nominal, 14.6 V full |

Pi 5: own 4-cell battery shield. Model: ____________  Shield checked 5.1 V at load: ____ V.
Ground: Pi 0 V -> USB -> Mega GND -> driver control `GND` -> driver power `GND` -> star stud. NO second ground wire between the two batteries.

| Step | Check | Result |
|---|---|---|
| 1 | Labels on both ends of all leads; drivers marked DRV_L, DRV_R; DIP setting written down | |
| 2 | Battery + to star stud: open. BUS+ bar to star: open | |
| 3 | Each driver `VCC` to its fuse holder, `GND` to the stud, `VCC` to `GND` open. Polarity checked (no reverse protection) | |
| 4 | Green / blue / black of H-L and H-R reach their driver and the right Mega pin / GND; PWM and DIR not on one node; no shorts | |
| 5 | Orange reaches `DRV_L` `5V` and switch `COM` only; yellow reaches both `SLP`, switch `NC`, R_PD, R_B. Neither touches the Mega 5V pin. Yellow to orange: closed with switch released, open pressed | |
| 6 | Driver control `GND` to power `GND`: closed (ASSUMED tie). `5V-SENS` to `5V-DRV`: open | |
| 7 | `VCC` 12.2 to 13.2 V at both drivers. `DRV_L` `5V` pin: ______ V. `EN-ESTOP` 5 V released, below 0.8 V pressed. Pin 30 LOW released, HIGH pressed | |
| 8 | PWM at the driver `PWM` pin: 20 kHz, clean | |
| 9 | BUS+ bar 12.2 to 13.2 V. `5V-SENS` 5 V, `3V3` 3.3 V | |
| 10 | One motor at a time (10 A fuse in): wheel turns forward. L1 L2 L3 R1 R2 R3 | |
| 11 | Per-side tests: both fwd, both back, right only, left only, spin left. Side wrong: swap `MA`/`MB` at that driver. Then solder the motor-side plugs | |
| 12 | E-stop: all wheels stop at once; latched; Pi and Mega stay on; cut yellow wire and pull the `DRV_L` fuse also stop all wheels; 500 ms watchdog. If a wheel still turns: no working `SLP`, use the relay fallback | |
| 13 | Ultrasonic, BNO085, MTF-02P: data on the Pi (bring-up guide) | |

Teleop test commands (10 Hz, wheels in the air): forward `{linear: {x: 0.1}}`, backward `{linear: {x: -0.1}}`, right only `{linear: {x: 0.1}, angular: {z: 0.306}}`, left only `{linear: {x: 0.1}, angular: {z: -0.306}}`.

Signed: ____________  Date: ____________
