# Wiring and Harness Guide

> **CHANGE 2026-12-15 (owner): the BNO085 and the MTF-02P are wired to the Raspberry Pi, NOT to the Mega.** BNO085: Pi 5 I2C bus 1 (pin 3 SDA, pin 5 SCL, 3.3 V logic, address 0x4A), read by `bno08x_driver` (rotation vector WITH magnetometer, owner 2026-12-15) and published on `/imu/data`. MTF-02P: Pi 5 UART0 (TX -> Pi pin 10 / GPIO15 RXD, optional RX <- Pi pin 8 / GPIO14 TXD, GND to Pi pin 6, device `/dev/ttyAMA0`, `dtparam=uart0=on`, 3.3 V logic, NO level shifter), read by `serial_bridge_node` (`flow_port`). The Mega keeps the motors, the ultrasonics, the E-stop, the battery divider and the arm; its firmware has `IMU_ENABLE 0` and `MICOLINK_ENABLE 0`, so the Mega sends no `0x20` and no `0x04` frame. Everything below that still shows the BNO085 on Mega pins 20/21 or the MTF-02P on Mega pin 19 (pin table, sections 5.5 and 7, netlist, figures 1, 11, 14) is **SUPERSEDED** and must be regenerated from `tools/wiring/netlist.py` (not done in this change). The Mega pins 18 to 21 are free. NOT bench-verified.

GUJCOST Robofest 6.0 rover. Raspberry Pi 5 + one Arduino Mega 2560 + 6 BTS7960 modules (one module per motor). This guide holds the wiring schematic, the Mega pin-out, the harness labels and wire tables, the ground plan, the USB plan and the team build procedure. A one-page workbench copy is in [WIRING_CARD.md](WIRING_CARD.md).

**Status.** Nothing here was wired or measured. Every pin comes from `firmware/mega_controller/include/config.h` (marked PROPOSED, not bench verified). Every value that no repo file confirms is marked **ASSUMED**. A value that is not in the repo and cannot be worked out is marked **UNKNOWN**: measure it or ask the owner. No pin was changed by the 2026-12-08 decision or by the 2026-12-09 redesign (E-stop, XT60 pairs, sensor wiring): the firmware is the same.

**Netlist.** The wiring is kept as one netlist, `tools/wiring/netlist.py`. Figure 10 (sheet 1), Figure 14 (sheet 2), Figure 7 (E-stop) and [WIRING_NETLIST.md](WIRING_NETLIST.md) (every net with every endpoint) are generated from it by `tools/wiring/gen_wiring.py`. `tools/wiring/check_wiring.py` checks it against `config.h` (pins), for shorts between nets that must stay apart, and for the 5 V and 3.3 V current budgets. To change the wiring: edit `netlist.py`, run the generator, run the checker. Section 13 lists the optimisation options.

**Owner decisions of 2026-12-08 (used in this file).**
* ONE BTS7960 module per motor: 6 modules for 6 motors. The owner has the 6 modules and 6 fuses of 10 A with inline holders (one per module). Nothing to buy for the drivers.
* The Raspberry Pi 5 is powered by its own battery shield / HAT with 4 cells (a UPS-style board on the Pi). The shield model and the cell type are not stated: fill them in (section 4.3). The Pi is a self-powered island. Its only link to the rover is USB.
* The LiFePO4 pack (4S2P IFR32650, 12.8 V nominal, 12.8 to 14.6 V, 12 Ah, 3C) is the MAIN MOTOR battery. It powers the motors and the rest of the rover, not the Pi.

**Design decisions of 2026-12-09 (used in this file; the owner asked for a cheaper E-stop and plug-and-play leads).**
* NO E-stop relay in the default build. The E-stop is a HARDWARE DRIVE DISABLE: one manual switch cuts the enable pins (`R_EN`, `L_EN`) of all 6 modules. No software is in that path. Section 7 gives the circuit, the limits and the optional power-cut relay.
* 12 XT60 pairs for the drive: 6 power leads (bus to module) and 6 motor leads (module to motor), plus the XT90-S at the battery. Each power lead has its own 10 A fuse at the bus end. Gender rule (**ASSUMED** convention): the live source side is female, the load side is male.
* The Mega 5 V pin feeds the sensors only (5 ultrasonic, MTF-02P, level shifters). The BNO085 breakout is powered from the Mega 3V3 pin, which is safe for a 3.3 V board and for a 3 to 5 V board. The module logic stays on the separate logic buck.

**Which source wins.** The firmware config wins over the old ESP32-era wiring guide (archived: `archive/2026-12-06/docs/wiring_guide.md`). Do not wire from the archived guide. Section 9 lists every difference.

Related: [guide index](README.md), [bring-up guide](BRINGUP_GUIDE.md) (power-on tests), [firmware setup](SETUP_FIRMWARE.md), [wiring card](WIRING_CARD.md).

## 1. Full wiring schematic

![Figure 10: power, drive and E-stop (sheet 1)](diagrams/10_full_wiring_schematic.svg)

*Figure 10, sheet 1. Power path, the 6 drive rows (fuse, XT60 pair, module, XT60 pair, motor), the logic buck and the E-stop circuit. Wires with the same net name are connected (`L_RPWM`, `L_LPWM`, `R_RPWM`, `R_LPWM`, `5V-LOG`, `EN-ESTOP`, `GND`). Dashed boxes are ASSUMED wiring, parts not bought, or parts that are off in the PoC.*

![Figure 14: Mega, sensors and sense inputs (sheet 2)](diagrams/14_mega_sensors_schematic.svg)

*Figure 14, sheet 2. The Mega pins, the 5 ultrasonic sensors, the BNO085 on I2C, the MTF-02P on UART, the battery divider, the pin-30 sense input, USB and the 5 V / 3.3 V current budget. Net names on both sheets are the same.*

How to read them:
* Thick line = battery or buck power. Thin line = signal. Grey line = USB.
* The arm servos and their rail are drawn, but the PoC runs without the arm (owner decision, `arm_enabled` false). Leave the servo buck unconnected for the PoC.
* The E-stop (Figure 7, section 7) disables the 6 modules only. The Pi, the Mega, the sensors and the logic buck stay powered. There is no relay in the default build. The circuit is **ASSUMED** and not bench tested.
* Every net with every endpoint is also in [WIRING_NETLIST.md](WIRING_NETLIST.md).

Power tree and one-side wiring:

![Figure 2: power tree](diagrams/02_power_tree.svg)

*Figure 2. Power tree. The motor battery is on the left. The Pi island is at the bottom.*

![Figure 4: one side, Mega to 3 modules](diagrams/04_bts7960_channel.svg)

*Figure 4. Left side. The right side is the same with pins 6 and 7 and lead H-R.*

## 2. Mega pin-out

![Figure 11: Mega pin-out](diagrams/11_mega_pinout.svg)

*Figure 11. The Mega pin-out of the first design (2026-12-06). The ultrasonic pins 32 to 41 are not drawn there: Figure 14 (sheet 2) and the table below are the complete list.*

| Pin | Direction | Function | Firmware name | Notes |
|---|---|---|---|---|
| 0, 1 | both | USB link to the Pi | `Serial` | 115200 8N1. Not a wiring point: the USB-B jack |
| 2 | out | Left side LPWM | `PIN_LEFT_PWM_L` | OC3B, 20 kHz |
| 5 | out | Left side RPWM | `PIN_LEFT_PWM_R` | OC3A, 20 kHz |
| 6 | out | Right side RPWM | `PIN_RIGHT_PWM_R` | OC4A, 20 kHz |
| 7 | out | Right side LPWM | `PIN_RIGHT_PWM_L` | OC4B, 20 kHz |
| 18 (TX1) | out | (free since 2026-12-15) | `Serial1` | SUPERSEDED: the MTF-02P is on the Pi UART now. Leave open |
| 19 (RX1) | in | (free since 2026-12-15) | `Serial1` | SUPERSEDED: leave open (`MICOLINK_ENABLE 0`). Old text: through a level shifter. Baud `MICOLINK_BAUD` 115200 (**ASSUMED**, reseller page) |
| 20 (SDA) | both | (free since 2026-12-15) | `Wire` | SUPERSEDED: the BNO085 is on the Pi I2C (`IMU_ENABLE 0`). Old text: 100 kHz, address 0x4A, then 0x4B. Through the I2C level shifter (section 5.5). The Arduino `Wire` library turns on the AVR internal pull-ups (to 5 V): another reason for the shifter with a 3.3 V board |
| 21 (SCL) | out | (free since 2026-12-15) | `Wire` | SUPERSEDED, same |
| 22 | out | Servo waist | `PIN_SERVO_WAIST` | Arm, off in the PoC |
| 23 | out | Servo shoulder | `PIN_SERVO_SHOULDER` | |
| 24 | out | Servo elbow | `PIN_SERVO_ELBOW` | |
| 25 | out | Servo wrist | `PIN_SERVO_WRIST` | Only with `ARM_HAS_WRIST 1`. The real arm has no wrist: leave open |
| 26 | out | Servo gripper | `PIN_SERVO_GRIPPER` | |
| 30 | in | E-stop sense | `PIN_ESTOP` | `INPUT_PULLUP`. LOW = healthy, HIGH = E-stop (firmware unchanged). Driven by the collector of the NPN Q1 (section 7); the same levels as a normally-closed switch to GND. With no E-stop fitted, jumper pin 30 to GND |
| 32, 33 | out, in | Ultrasonic front-left TRIG, ECHO | `PIN_US_FL_TRIG`, `PIN_US_FL_ECHO` | **ASSUMED** 5 V sensors (model not in the repo). The echo goes straight to the Mega. Section 5.5 |
| 34, 35 | out, in | Ultrasonic front-right TRIG, ECHO | `PIN_US_FR_*` | same |
| 36, 37 | out, in | Ultrasonic rear-left TRIG, ECHO | `PIN_US_RL_*` | same |
| 38, 39 | out, in | Ultrasonic rear-right TRIG, ECHO | `PIN_US_RR_*` | same |
| 40, 41 | out, in | Ultrasonic rear-centre TRIG, ECHO | `PIN_US_REAR_*` | same. One sensor pings every 33 ms, round robin (about 6 Hz per sensor) |
| A0 | in | Grip current | `PIN_GRIP_CURRENT_ADC` | ACS712-class sensor, 2 A per V (UNVERIFIED). Not bought. Open |
| A1 | in | Battery voltage | `PIN_BATTERY_ADC` | Divider ratio 4.0 (placeholder), 100 nF at the pin. The bottom resistor returns to the Mega GND (**ASSUMED** decision, section 6) |
| 5V | | Mega 5 V pin | | Net `5V-SENS`: 5 ultrasonic sensors, MTF-02P, level-shifter high sides, 100 uF. It does NOT feed the 6 BTS7960 modules (section 3.3) and it is NOT the net `5V-LOG` |
| 3V3 | | Mega 3.3 V pin | | Net `3V3`: BNO085 `VIN` and the low-side reference of both level shifters. Arduino figure 50 mA maximum (**ASSUMED**, not checked in the repo) |
| GND | | Mega GND | | Net `GND`: joins the 6 BTS7960 logic `GND` pins through leads H-L and H-R, and every sensor ground |

Rules from `config.h` (do not break them when you re-wire):
* Keep motor PWM off pins 44 to 46 (Servo library, Timer5) and off pins 4 and 13 (Timer0, `millis()`).
* Mega pins are 5 V logic and drive signal inputs only. Never power a load from a pin.
* Pins 14 to 17 are free (USART3 and USART2).

## 3. Drive wiring: 6 modules, 2 PWM pairs

### 3.1 Which motor is where

Left is +y of `base_link`. Front is +x. Wheel names are the URDF names used in `BRINGUP_GUIDE.md` section 3.2. Which physical wheel is "front-left" must be written on the chassis by the mech team (**ASSUMED**: the repo has no photo or drawing of the real wheel order).

| Module | Side | Position | URDF wheel | Mega pins (shared per side) | Signal lead | Power lead | Motor lead |
|---|---|---|---|---|---|---|---|
| L1 | left | front | `wheel_fl` | 5 (RPWM), 2 (LPWM) | H-L | P-L1 | M-L1 |
| L2 | left | middle | `wheel_ml` | 5, 2 | H-L | P-L2 | M-L2 |
| L3 | left | rear | `wheel_rl` | 5, 2 | H-L | P-L3 | M-L3 |
| R1 | right | front | `wheel_fr` | 6 (RPWM), 7 (LPWM) | H-R | P-R1 | M-R1 |
| R2 | right | middle | `wheel_mr` | 6, 7 | H-R | P-R2 | M-R2 |
| R3 | right | rear | `wheel_rr` | 6, 7 | H-R | P-R3 | M-R3 |

All motors of a side get the same duty (open loop, no encoders). Per module: one motor, 7.5 A max load (INVENTORY), 10 A fuse. The BOM says an uncooled module carries about 15 A continuous [E, U], so one motor per module has margin. That is better than the old 2 + 1 split.

Buying: nothing. The owner has the 6 modules and the 6 fuses (10 A) with inline holders (confirmed 2026-12-08). The 2026-12-01 quotation listed only 4 modules; the other 2 came separately.

### 3.2 Fan-out: 3 module inputs on each Mega pin

Each of the pins 5, 2, 6 and 7 drives the `RPWM` or `LPWM` input of 3 modules.
* The repo has no input-current or input-capacitance figure for the BTS7960 module inputs. The AVR pin limits are also not in the repo. Both are **UNKNOWN** here.
* **ASSUMED**: the PWM inputs are logic inputs (they carry no motor current), so 3 inputs on one pin is normal use. Check the ATmega2560 data sheet for the pin limits and the data sheet or silk screen of your module for the input circuit.
* Bench check (needs a multimeter or scope, no motor power): connect H-L to all 3 left modules, leave B+ OFF, run `/cmd_vel` at a low speed (10 Hz publisher, section 8 step 8). Compare the PWM at the module end with the PWM at the Mega pin: 20 kHz, clean edges, same amplitude. Then drive full duty and read the pin voltage with all 3 modules connected: it must stay close to the value with 1 module connected. Write the result on the wiring card.
* If the signal is weak: keep the lead short, or add one buffer per side (a part decision for the owner; none is in the BOM).

### 3.3 Logic 5 V: do not take it from the Mega

`VCC`, `R_EN` and `L_EN` of each module need 5 V. The repo says: tie `R_EN` and `L_EN` high (to 5 V). It names no 5 V source (**ASSUMED** earlier: the Mega 5 V pin). The design of 2026-12-09 uses FOUR separate supply nets. Never join two of them:

| Net | Source | Feeds | Switched by the E-stop? |
|---|---|---|---|
| `5V-LOG` | logic buck (this section) | `VCC` of the 6 modules, the E-stop switch `COM` | no |
| `EN-ESTOP` | `5V-LOG` through the E-stop switch (section 7) | `R_EN` and `L_EN` of the 6 modules (12 pins), R_PD, R_B | YES |
| `5V-SENS` | Mega 5 V pin (from the Pi USB) | 5 ultrasonic sensors, MTF-02P, level-shifter high sides | no |
| `3V3` | Mega 3V3 pin | BNO085 `VIN`, level-shifter low sides | no |
* Logic current of one module: **UNKNOWN** (not in the repo). Other loads on the Mega 5 V: Mega itself about 100 mA (BOM), MTF-02P 40 mA (INVENTORY), BNO085 and the 5 ultrasonic sensors in `config.h`: current not in the repo.
* The Mega is powered from the Pi USB, which comes from the Pi battery shield. Six module VCC lines on that path would load the Pi supply. A short on one module would pull the Pi down.
* **Recommendation (not a repo decision):** a small separate 5 V logic buck from the motor battery feeds the net `5V-LOG` (`VCC` of all 6 modules, and the E-stop switch, which makes `EN-ESTOP`). The Pi no longer needs a buck (section 4.3), so buck 1 of the two "12 A 300 W" bucks in `INVENTORY_FINAL.md` is free: reuse it. Set the output to 5.0 V (**ASSUMED** value) with a multimeter BEFORE you connect any module. Put a small fuse in its input (2 A, **ASSUMED**: size it after you measure the logic current). Take its input from the BUS+ bar (after the master switch). The E-stop must NOT cut this input: the buck must stay on so that the switch has a supply. Join its minus to the star ground stud.
* Why `VCC` is not on the switched net: many BTS7960 boards buffer their inputs with a chip powered from `VCC`. If `VCC` were cut while the Mega still drives RPWM, the PWM pins could back-power that chip through its input diodes. Cutting only the enable pins avoids that. Check your module: **UNVERIFIED** (no schematic in the repo).
* The Mega 5 V pin is not connected to any module. Never join `5V-LOG` to the Mega 5 V pin: two 5 V sources in parallel.
* Measure the logic current with all 6 modules connected and write it on the wiring card.

### 3.4 Pin table of one BTS7960 module

The module has a signal header and two screw-terminal pairs. Pin order on the header differs between makers: read the silk screen on your module.

| Module pin | Wire | Goes to | Notes |
|---|---|---|---|
| `RPWM` | green, lead H-L or H-R | Mega pin 5 (left) or 6 (right) | 20 kHz |
| `LPWM` | blue, lead H-L or H-R | Mega pin 2 (left) or 7 (right) | 20 kHz |
| `R_EN` | yellow | net `EN-ESTOP` | switched by the E-stop. One yellow wire feeds `R_EN` and `L_EN` (join them at the header) |
| `L_EN` | yellow | net `EN-ESTOP` | same wire as `R_EN` |
| `R_IS`, `L_IS` | none | open | not read by the firmware (**ASSUMED** safe) |
| `VCC` | orange | net `5V-LOG` | NOT switched by the E-stop |
| `GND` | black, lead H-L or H-R | Mega GND | logic ground |
| `B+` | red, lead P-xx | BUS+ bar, through the 10 A fuse and the XT60 pair | 14 AWG |
| `B-` | black, lead P-xx | star ground stud, through the other pole of the XT60 pair | 14 AWG, short |
| `M+` | red, lead M-xx | motor red wire | swap with `M-` if the wheel runs backwards |
| `M-` | black, lead M-xx | motor black wire | twisted with `M+`, 0.1 uF across the motor |

## 4. Power

### 4.1 Motor side: fuse chain

Motor battery (+) -> XT90-S -> main fuse -> master switch -> BUS+ bar -> one 10 A inline fuse per module (at the bar end) -> XT60 pair (power lead) -> `B+`. Each `B-` returns through the other pole of the same XT60 pair to the star ground stud. Battery minus goes to the same stud. There is NO relay in this chain in the default build (section 7).

| Item | Value | Basis |
|---|---|---|
| Motor battery | 12.8 V nominal, 12.8 to 14.6 V, 12 Ah, 3C = 36 A continuous, 10 V cutoff, BMS 40 A | INVENTORY section 1, BOM section 5 |
| Main fuse | 30 A is the BOM first choice. **Size is OPEN** (BOM section 4) | arithmetic below |
| Fuse per module | 10 A, inline holder (owner has 6) | owner, 2026-12-08 |
| Motor | 7.5 A max load. Stall current is **not stated** | INVENTORY section 1 |
| Wire | 12 AWG battery to bus. 14 AWG to modules and motors | BOM section 4 |

Main fuse arithmetic (model values from `BOM_FINAL.md` section 4, marked [E]):
* All 6 motors at max load: 6 x 7.5 A = **45 A**. This is above the pack rating of 36 A (3C), above the BMS limit of 40 A, and above a 30 A fuse.
* Normal driving draws far less: flat about 9 A, 30 deg ramp about 25.7 A, 50 deg ramp about 36.9 A [E]. Add the logic buck (UNKNOWN, small). The Pi is no longer on this bus.
* 30 A holds a 30 deg ramp (25.7 A) and trips on a long 50 deg climb (36.9 A). A bigger fuse needs a BMS and wire that match. The size stays **OPEN**: the owner decides after the real motor current is measured.
* Six 10 A branch fuses add up to 60 A. That is normal: the main fuse protects the trunk, the branch fuses protect each lead and module.
* 10 A is 1.33 x the 7.5 A max load. Stall current is unknown, so a stalled wheel may blow the fuse. That is the intended safe failure. If a fuse blows during normal driving, measure the motor current before you fit a bigger fuse (the BOM value was 15 A).
* Battery voltage limit: a full pack is 14.6 V. The motor rating is 12 V (14.6 V is 22 % above it; `INVENTORY_FINAL.md` section 5 lists a duty cap as a follow-up). The BTS7960 module range is 6 to 27 V in an archived listing (`archive/2026-12-06/docs/hardware_procurement_guide.md`); no data sheet or board marking was checked: **ASSUMED**. Read the module marking.

Other branches on the main bus (after the master switch):

| Branch | Fuse | Note |
|---|---|---|
| Logic buck 5 V (section 3.3) | 2 A (**ASSUMED**) | recommended. Taken from the BUS+ bar, not switched by the E-stop |
| Servo buck | 10 A (BOM) | arm is OFF in the PoC: leave it open |
| Battery divider tap (A1) | none (30 k top resistor) | Figure 3 |

The BOM 6-way fuse block is no longer needed for the drive modules: the owner fuses are inline. Use the block (if bought) for the logic buck and servo buck, or skip it. Fuse type of the inline holders (blade or glass) is not stated: **UNKNOWN**.

### 4.2 Rail terminals

* Star ground stud or 60 A bus bar: battery minus (through the XT90-S), 6 x XT60 `-` pole (the `B-` returns), logic buck minus, servo buck minus, rail capacitor and TVS = about 11 to 15 positions (fewer when a non-isolated buck uses one wire for its input and output minus). Check the bar has enough positions (**ASSUMED**: the BOM lists 2 bars).
* BUS+ bar: master switch output, 6 fused power leads, the 2 A logic buck fuse, the servo buck fuse (arm off), the divider top resistor, the 2200 uF capacitor and the TVS = up to 11 positions. Use the second BOM bus bar (**ASSUMED**). Each tap is 10 A at most, so the position of the battery feed on the bar does not matter.

### 4.3 Pi island (own battery, not on the motor bus)

| Item | Value |
|---|---|
| Supply | 4-cell battery shield / HAT on the Raspberry Pi 5 |
| Shield model | ______________________ (owner fills in) |
| Cell type, voltage | ______________________ (owner fills in) |
| Pi 5 requirement in the repo | 5.1 V at up to 5 A (25.5 W), fed on the 5 V pins (`BOM_FINAL.md` section 6, `INVENTORY_FINAL.md` section 2). Check the Raspberry Pi 5 power specification for the rest |
| USB current | With 5 V pin feed the Pi 5 limits USB to 600 mA unless `usb_max_current_enable=1` is set in `config.txt` (BOM, unverified). The LiDAR, the Mega and the cameras are on the Pi USB: confirm the shield supplies the whole load |
| Check | Measure 5.1 V at the Pi under load and run `vcgencmd get_throttled` (bring-up guide section 11) |

* No buck, no fuse, no wire from the motor battery to the Pi. The old Pi buck (5.1 V) and its 7.5 A fuse are removed from the plan.
* The E-stop cannot cut the Pi: it only switches the module enable pins, and the Pi has no connection to them.
* The shield's own switch and charging are the Pi team's items.

## 5. Harness: labels, connectors, colours, wires

Print each ID on heat-shrink labels at BOTH ends of every lead. The colour code is **ASSUMED** (the repo documents only red and black for 12 and 14 AWG silicone): use it, and write it on the card.

| Signal | Colour |
|---|---|
| `RPWM` | green |
| `LPWM` | blue |
| `5V-LOG` (module `VCC`) | orange |
| `EN-ESTOP` (`R_EN`, `L_EN`) | yellow |
| signal / logic GND | black (thin) |
| power plus, `M+` | red (14 AWG) |
| power minus, `M-` | black (14 AWG) |

Connectors: only the types in `BOM_FINAL.md` section 7 and `INVENTORY_FINAL.md` are used. A plug that is not in them is marked ND (not documented).

### 5.1 Signal harness (Mega to modules)

One lead per side with 5 wires. At the module end each lead splits to 3 modules (3 branches of 5 wires). At the controller end only green, blue and black go to the Mega. Orange goes to the logic buck output (`5V-LOG`) and yellow goes to the E-stop circuit (`EN-ESTOP`, section 7). NEITHER goes to the Mega 5V pin.

| ID | Wires | From | To | Connector | Gauge |
|---|---|---|---|---|---|
| H-L | green, blue, black, orange, yellow | Mega pin 5, pin 2, GND (orange: node `5V-LOG`; yellow: node `EN-ESTOP`) | modules L1, L2, L3 | Mega end: Dupont or the Mega screw-terminal shield. Splits: WAGO 221 (one in, three out = 4 conductors per split: check the WAGO variant). Module end: Dupont female on the module header | ND |
| H-R | green, blue, black, orange, yellow | Mega pin 6, pin 7, GND (orange: node `5V-LOG`; yellow: node `EN-ESTOP`) | modules R1, R2, R3 | same | ND |

Count of splits: 5 nets x 2 sides = 10 WAGO. The BOM lists 10 WAGO 221. The nodes need more joints (**ASSUMED** count): `5V-LOG` (buck out, 2 leads, switch COM = 4 conductors), `EN-ESTOP` (switch NC, 2 leads, R_PD, R_B = 5 conductors), `GND` (Mega GND, 2 leads, Q1 emitter, R_PD, divider, sensor block = about 8 conductors). Buy at least 4 more WAGO. Section 13 (option O-1) removes most of these splits.

Branch wires on one module header (6 positions used): `RPWM` green, `LPWM` blue, `VCC` orange, `R_EN` + `L_EN` yellow (one wire, joined at the header), `GND` black.

### 5.2 Power leads (rail to module)

| ID | From | To | Wires | Connector | Gauge |
|---|---|---|---|---|---|
| P-L1, P-L2, P-L3 | BUS+ bar (red, through the 10 A inline fuse at the bar end), star ground stud (black) | modules L1 to L3, `B+` and `B-` | red + black twin | one XT60 pair per lead: the female half on the bus side (fuse, then plug), the male half as a pigtail on the module. Ring terminals at the bars, ferrules in the module screw terminals | 14 AWG |
| P-R1, P-R2, P-R3 | same | modules R1 to R3 | red + black twin | same | 14 AWG |

XT60 count: 6 power leads = 6 pairs (12 housings). The poles are keyed, so a reversed plug is not possible with one make of connector. Use ONE gender rule on all 12 pairs and write it on the card.

### 5.3 Motor leads (module to motor)

| ID | From | To | Wires | Connector | Gauge |
|---|---|---|---|---|---|
| M-L1, M-L2, M-L3 | module `M+`, `M-` | left front, middle, rear motor | red + black, twisted | ferrules at the module, then one XT60 pair per lead: female half on the module side, male half on the motor side (**ASSUMED** rule). `M+` on the `+` pole | 14 AWG |
| M-R1, M-R2, M-R3 | module `M+`, `M-` | right front, middle, rear motor | red + black, twisted | same | 14 AWG |

XT60 count: 6 motor leads = 6 pairs. With the 6 power leads that is **12 pairs** (24 housings), plus the XT90-S. The BOM buys 14 pairs (2 spare).

Put 0.1 uF across each motor at the motor end. Keep signal wires 5 cm from motor leads. A wheel that runs backwards is fixed by swapping `M+` and `M-` in the MOTOR-side plug (re-solder). To avoid that work, do the direction test (section 8 step 9) with the motor-side plugs only pushed on, or with the wires in the screw terminals, and solder the plug last.

### 5.4 Other power cables

| ID | From | To | Signal | Gauge | Connector | Colour |
|---|---|---|---|---|---|---|
| P1 | Battery + | Main fuse (via XT90-S) | +12.8 V | 12 AWG | XT90-S anti-spark | red |
| P2 | Main fuse | Master switch, then main bus | +12.8 V | 12 AWG | ring terminals or ferrules | red |
| P3 | Battery - | Star ground stud | 0 V | 12 AWG | ring terminal | black |
| P4 | (not used: the E-stop relay was removed 2026-12-09) | The BUS+ bar IS the main bus. It feeds the 6 fused leads directly | +12.8 V | | | |
| P8 | BUS+ bar | 2 A fuse, then logic buck input (recommended) | +12.8 V | 16 AWG (**ASSUMED**) | WAGO or XT60 (ND) | red |
| P9 | Logic buck output | WAGO node `5V-LOG` (orange wires of H-L and H-R, and the E-stop switch `COM`) | +5 V | ND | WAGO | orange |
| P10 | Main bus | Fuse 10 A, then servo buck input (arm off) | +12.8 V | 16 AWG | XT60 pair (**ASSUMED**) | red |
| P11 | Servo buck output (+2200 uF) | Servos (5) | +6.0 to 7.4 V | 14 AWG | ND | red / black (**ASSUMED**) |
| P12 | Bus | Divider top resistor R1 (30 k) | +12.8 V sense | ND | ND | ASSUMED |
| P13 | Node `5V-LOG` | E-stop switch `COM`; switch `NC` to node `EN-ESTOP` (yellow wires of H-L and H-R, R_PD, R_B) | +5 V, mA | ND | screw terminal or WAGO | orange to the switch, yellow after it (**ASSUMED**, section 7) |
| P14 | Mega 5V pin | WAGO block `5V-SENS`: 5 ultrasonic `VCC`, MTF-02P 5 V, level-shifter `HV` pins, 100 uF | +5 V, about 0.2 A | ND | WAGO | red |
| P15 | Mega 3V3 pin | BNO085 `VIN`, level-shifter `LV` pins | +3.3 V, mA | ND | JST-SH lead (Qwiic) | ASSUMED |

The Pi has no cable here: its supply is the shield (section 4.3). The old cables P8 (Pi buck input) and P9 (Pi buck output) of the 4-module design are removed.

### 5.5 Other signal cables

| ID | From | To | Signal | Gauge | Connector | Colour |
|---|---|---|---|---|---|---|
| S7 | Q1 collector (net `ESTOP-SENSE`) | Mega pin 30 | E-stop sense, LOW = healthy | ND | screw terminal | ASSUMED (section 7). Bench: jumper pin 30 to GND |
| S8 | Mega pins 20, 21 | I2C level shifter HV1, HV2; LV1, LV2 to BNO085 SDA, SCL | I2C 100 kHz | ND | JST-SH 1 mm 4-pin lead (Qwiic) on the BNO side | ASSUMED (the shifter is needed for a 3.3 V board: the Mega `Wire` library turns on pull-ups to 5 V) |
| S9 | Mega 3V3, GND | BNO085 VIN, GND; shifter LV and GND | power | ND | same lead | ASSUMED (breakout type UNKNOWN: 3V3 is safe for a 3.3 V board and for a 3 to 5 V board) |
| S10 | MTF-02P TX | Level shifter 2: LV1, then HV1 to Mega pin 19 | UART 115200 | ND | JST-SH SH1.0-4P lead | ASSUMED (pin order: read the sensor label). MTF RX and Mega pin 18: open |
| S11 | Node `5V-SENS` | MTF-02P 5 V, GND | power 40 mA | ND | same lead | **ASSUMED** source (Mega 5V pin) |
| S12 | Divider mid-point | Mega A1 | 0 to 3.65 V | ND | solder or terminal | ASSUMED |
| S13 | Grip current sensor | Mega A0 | analog | ND | ND | not bought, arm off |
| S14 | Mega pins 22, 23, 24, 26 | Servo signal wires | 50 Hz servo | ND | servo 3-pin header | servo colours (ND) |

Ultrasonic sensors (5 leads, 4 wires each). The sensor model is not in the repo and the sensors are not bought: the table is for **ASSUMED** 5 V, 4-pin TRIG/ECHO sensors of the HC-SR04 class. Check the real pin order before you build the leads.

| ID | From | To (sensor `VCC`, `TRIG`, `ECHO`, `GND`) | Wires | Connector | Note |
|---|---|---|---|---|---|
| S15 | Mega 32 (TRIG), 33 (ECHO), node `5V-SENS`, GND | front-left sensor | 4, twisted in pairs | JST-XH 4-pin (ND) | `PIN_US_FL_*` |
| S16 | Mega 34, 35, `5V-SENS`, GND | front-right sensor | 4 | same | `PIN_US_FR_*` |
| S17 | Mega 36, 37, `5V-SENS`, GND | rear-left sensor | 4 | same | `PIN_US_RL_*` |
| S18 | Mega 38, 39, `5V-SENS`, GND | rear-right sensor | 4 | same | `PIN_US_RR_*` |
| S19 | Mega 40, 41, `5V-SENS`, GND | rear-centre sensor | 4 | same | `PIN_US_REAR_*` |

* The echo is a 5 V signal into a 5 V Mega pin: no shifter. The sensors sit at the top-plate corners, so each lead is up to about 1 m (**ASSUMED**): keep it away from the motor leads and put the 100 uF capacitor at the 5 V block.
* The sensors are NOT on `EN-ESTOP`. The E-stop does not switch them.
* Current budget on the Mega 5 V pin: see Figure 14 and [WIRING_NETLIST.md](WIRING_NETLIST.md) (about 0.18 A estimated, against the 0.5 A USB limit: an estimate, not a measurement).

### 5.6 USB cables

| ID | From | To | Signal | Cable | Connector | Colour |
|---|---|---|---|---|---|---|
| U1 | Mega USB-B | Pi USB-A | `/dev/ttyMEGA`, 115200 8N1, powers the Mega, and is the ONLY ground link to the Pi | USB A-B + ferrite (BOM) | USB | ND |
| U2 | RPLiDAR | Pi USB-A | `/dev/ttyRPLIDAR`, 460800 (C1, R2) | USB cable of the LiDAR | USB | ND |
| U3 | USB webcam (optional) | Pi USB-A | `/camera/image_raw` needs a driver node | webcam cable | USB | ND |
| U3b | USB webcam for the DOWNWARD camera (optional, `down_camera:=true`) | Pi USB-A | `/dev/video_down` (udev alias per USB port, not written yet), `/camera_down/image_raw` by `v4l2_camera` | webcam cable | USB | ND |
| U4 | Gamepad (teleop only) | Pi USB-A | `joy` | gamepad cable | USB | ND |

## 6. Ground and return paths

![Figure 12: star ground](diagrams/12_ground_star.svg)

*Figure 12. One star ground stud near the battery minus. Power returns on the left, logic returns on the right.*

* One brass stud or 60 A bus bar next to the battery minus. Every motor-side return meets there.
* The Pi has its own battery. Its 0 V reaches the rover through ONE path only: the USB cable U1 to the Mega GND. From the Mega GND the path goes through leads H-L and H-R to the module logic `GND` pins, and from each module (if its logic `GND` is tied to `B-` on the board: **ASSUMED**, check with a meter) through `B-` to the star stud and the motor battery minus.
* Do NOT add a second ground wire between the Pi battery and the motor battery. It makes a ground loop. Add one only if a measurement shows a floating or noisy ground, and then only after you ask the owner.
* The `GND` wire of H-L and H-R carries logic current only. The motor return goes `B-` to the stud only, with a short 14 AWG lead. Use `B-` leads of equal length.
* Divider bottom leg: the design of 2026-12-09 returns it to the Mega GND (the ADC reference ground), so it is on the net `GND`. Figure 3 (older) draws it at the star stud. **ASSUMED** decision: the owner confirms. The difference is the voltage drop on the module `B-` leads (tens of mV, under 1 % of the reading).
* `EN-ESTOP` is referenced to the net `GND` through R_PD, and Q1 emitter is on `GND`. Both are on the logic ground, with the module `GND` pins.
* Pin 30 reads Q1. If the module `GND` to `B-` tie is NOT there (meter, section 8 step 4), the logic ground floats: stop and ask. Option O-3 in section 13 adds a dedicated ground wire.
* Noise rules (from the archived ESP32-era guide, section 4; they still hold): 0.1 uF across each motor, twisted motor leads, signal and I2C wires 5 cm from motor leads.

## 7. E-stop wiring (hardware drive disable, no relay)

Decision of 2026-12-09 (owner: the relay is too expensive, the E-stop must be manual with no software). The circuit is **ASSUMED** and NOT bench tested. Figure 7 shows it with a truth table; Figure 10 shows it in place.

![Figure 7: E-stop hardware path](diagrams/07_estop_loop.svg)

**Circuit.**
1. Net `5V-LOG` (logic buck, always on) goes to the `COM` pin of the mushroom switch. The switch `NC` pin makes the net `EN-ESTOP`. Healthy = switch closed = `EN-ESTOP` is 5 V.
2. `EN-ESTOP` goes (yellow wires) to `R_EN` and `L_EN` of all 6 modules: 12 pins. A 10 k pull-down (R_PD) to `GND` holds it low when the switch is open.
3. Module `VCC` stays on `5V-LOG`. Only the enable pins are switched (section 3.3 says why).
4. Sense for the firmware: `EN-ESTOP` goes through R_B (10 k) to the base of an NPN transistor Q1 (2N2222 or BC547 class, **ASSUMED**). The emitter is on `GND`. The collector goes to Mega pin 30 (internal pull-up). Healthy: Q1 on, pin 30 LOW. Pressed, wire cut or logic buck dead: Q1 off, pin 30 HIGH = E-stop. These are the levels the firmware expects (`ESTOP_ACTIVE_LEVEL HIGH`): no firmware change. The `NO` pin of the switch is not used.
5. The Mega zeroes its PWM and latches when pin 30 is HIGH, as before. The hardware path does not depend on that.

**What it does and does not do.**
* Does: with `EN-ESTOP` low, every module output stage switches off. The Mega, the Pi or a software fault cannot re-enable it. A cut wire to the switch or a dead logic buck gives the same result (fails safe). Switch current is a few mA, so a small signal switch is enough (INVENTORY: 16 mm latching 3-pin, rated as a signal switch).
* Does NOT brake. The motors COAST. On a slope the rover can roll.
* Does NOT cut battery power. B+, `M+` and `M-` stay live. If a module output stage fails shorted (a known failure mode of this driver type), that motor can keep running with the enables low. A power-cut relay would stop it.
* Does NOT cut the Pi, the Mega, the sensors or the logic buck: they stay on, so `estop` is still reported.
* Check the rulebook. The Robofest 6.0 / IGVC E-stop wording was NOT read for this design. If it needs a power cut, add the option below.

**Optional power-cut relay (NOT in the default build, not bought, not drawn).** One 12 V automotive relay rated 40 A or more, in the BUS+ feed of the 6 branch fuses (NOT in the logic buck input). Coil from the BUS+ bar to the drain of a logic-level MOSFET or NPN, the gate/base driven by `EN-ESTOP`, with a 1N4007 across the coil (cathode to +). The one switch then drops the relay and the enables together. The two SRA-12VDC-CL 20 A relays of the INVENTORY are too small for the 45 A worst-case trunk (6 x 7.5 A): one per side (22.5 A) is marginal. See `INVENTORY_FINAL.md` section 3.

**Bench items (needs a multimeter, no motor power).**
* With the switch open, `EN-ESTOP` must read below 0.8 V (**UNVERIFIED** limit). Some module boards have on-board pull-ups on the enable pins that can fight a 10 k pull-down. If it reads higher, lower R_PD or fit a buffer.
* Enable input current of one module: **UNKNOWN**. Measure it with all 6 connected, with the switch closed.
* With the switch open and the Mega sending PWM, `M+` to `M-` of each module must read about 0 V.
* Old guide: the E-stop sat inline on the main feed and cut everything, including the Pi. The Pi has its own battery shield and is not on the rover bus: the E-stop cannot cut it.

## 8. Team build procedure (power OFF until step 5)

Needs: the printed [wiring card](WIRING_CARD.md), a multimeter, the 6 modules, the 6 fuses and holders, the labels. Two people. The robot has its wheels OFF the ground for steps 5 to 11 (put it on a stand). Fuses are OUT until the step says to insert them. Stop at the first fail.

1. **Labels and layout.** Label all leads H-L, H-R, P-L1 to P-R3, M-L1 to M-R3 at both ends. Mount the 6 modules and write L1 to R3 on each. Fit the star ground stud and the BUS+ bar. Check the module marking: the voltage range must cover 14.6 V.
2. **Power leads and rails (battery disconnected, main fuse out).** Build P-L1 to P-R3: red through the 10 A inline holder (fuse OUT) at the BUS+ bar, then the female XT60 half; black to the star stud. The male XT60 pigtail goes on the module. Build P1 to P3 (P4 is not used). Check: ring terminals tight, no bare copper.
3. **Motor and signal leads.** Build M-L1 to M-R3 (twisted, 0.1 uF at the motor; XT60 on the module side, motor-side plug NOT soldered yet: step 9). Build H-L and H-R (5 wires) with the WAGO splits and the Dupont ends. Connect the logic buck (not yet to the modules). Build the E-stop circuit (section 7): switch, R_PD, R_B, Q1. Check: the orange and yellow wires do NOT reach the Mega 5V pin.
4. **Continuity checks (power OFF, all fuses out). Write each result on the card.**
   * Battery + to star stud: open (no short). BUS+ bar to star stud: open.
   * Each P lead: the red wire at the fuse holder reads to the module `B+` pin; the black wire reads to the star stud and to the module `B-`. `B+` to `B-` of each module: open.
   * Each H lead: green reaches `RPWM` of the 3 modules of that side and the Mega pin (5 left, 6 right). Blue reaches `LPWM` and pin 2 (left) or 7 (right). Black reaches `GND` of the 3 modules and Mega GND. Green to blue to black: no short.
   * Orange: reaches `VCC` of all 6 modules, the logic buck output and the switch `COM`. Orange to Mega 5V pin: open. Orange to black: open.
   * Yellow: reaches `R_EN` and `L_EN` of all 6 modules (12 pins), the switch `NC`, R_PD and R_B. Yellow to Mega 5V pin: open. Yellow to black: open (R_PD is 10 k: read the resistor, not 0 ohm). Yellow to orange: closed with the switch released, open when pressed.
   * Module `GND` pin to `B-` of the same module: closed (the ASSUMED internal tie). Write the result on the card. If it is open, stop.
   * Ultrasonic leads: each `VCC` reaches the `5V-SENS` block, each `GND` reaches Mega GND, `TRIG` and `ECHO` reach the right pins (32/33, 34/35, 36/37, 38/39, 40/41). `5V-SENS` to `5V-LOG`: open. `5V-SENS` to Mega 3V3: open.
   * BNO085: SDA and SCL reach pins 20, 21 only through the shifter; `VIN` reaches the Mega 3V3 pin, not 5V.
   * Left lead to right lead: green-left to green-right open (different pins).
   * M leads: `M+` and `M-` of each module reach the right motor and are not shorted to each other or to `B-`.
   * Mega pin 30 (with Q1 NOT yet powered): open to GND. The pin 30 level is checked in step 5.
5. **Logic power, no motor power.** Do NOT insert the 10 A fuses. Insert the main fuse, close the master switch (or connect the logic buck input only). Measure the logic buck output: 5.0 V (**ASSUMED**) before you connect the orange and yellow wires to the modules. Then connect them and measure the current. Write it on the card. With the E-stop released: `EN-ESTOP` reads 5 V and pin 30 reads LOW (Q1 on). Press the E-stop: `EN-ESTOP` reads below 0.8 V (**UNVERIFIED** limit) and pin 30 reads HIGH. Measure `5V-SENS` (5 V) and `3V3` (3.3 V) with the Mega on USB.
6. **Mega and link.** Power the Pi from its shield. Connect USB U1. Flash and check the link (bring-up guide step (c)). Measure the PWM at the module header (section 3.2 bench check).
7. **Rail check.** Switch the master switch on, E-stop released. Measure the BUS+ bar 12.2 to 13.2 V (LiFePO4). Switch off.
8. **First power, one module at a time.** Start only the drivers (`bench.launch.py`, bring-up guide step (i)). Insert the 10 A fuse of module L1 only. Switch on. Publish a slow command with a second person at the E-stop:
   `ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"`
   Module L1 wheel must turn. Wheel forward = the front of the rover moves forward. Stop with Ctrl-C and the E-stop. Repeat for L2, L3, R1, R2, R3 (insert one more fuse each time, keep the earlier ones).
9. **Per-side direction test** (the table of bring-up guide step (i)). Fuses of all 6 modules in, wheels in the air:

   | Test | Command (10 Hz) | Expected |
   |---|---|---|
   | Both forward | `{linear: {x: 0.1}}` | all 6 wheels forward |
   | Both backward | `{linear: {x: -0.1}}` | all 6 wheels backward |
   | Right side only | `{linear: {x: 0.1}, angular: {z: 0.306}}` | right 3 wheels only |
   | Left side only | `{linear: {x: 0.1}, angular: {z: -0.306}}` | left 3 wheels only |
   | Spin left | `{angular: {z: 0.5}}` | left backward, right forward |

   If ONE wheel runs backwards: switch off, swap `M+` and `M-` of THAT motor only (in its motor-side XT60 plug: re-solder; or at the module screw terminal while the plug is not yet soldered). If a whole side runs backwards: swap on its 3 motors. Solder the motor-side plugs only after this test passes. **Never swap the PWM pins or the RPWM and LPWM wires**: the firmware, the planner and the module logic expect `RPWM` on the forward pin. Mirrored motors on the two sides are normal: they often need opposite `M+` and `M-`.
   If one wheel does not turn: check its fuse, `5V-LOG` at its header, `RPWM` and `LPWM` at its header, `B+` and `B-`. Touch the modules after 2 minutes: stop if too hot.
10. **E-stop test** (bring-up guide step (d)): command a slow forward move, press the E-stop: all 6 wheels stop driving at once (they COAST, no brake) and `estop` is `true`. Meter: `EN-ESTOP` below 0.8 V, pin 30 HIGH, `M+` to `M-` of each module about 0 V. Release: it stays latched in the firmware. Clear with `true` then `false` on `/estop`. Then test the cut-wire cases with the wheels in the air: unplug the yellow wire at the switch (all wheels stop); unplug the logic buck input (all wheels stop). Test the 500 ms watchdog: Ctrl-C the publisher, the wheels stop within 0.5 s. Check that the Pi and the Mega stay on when the E-stop is pressed.
11. **Close up.** Sign the card. Put the wheels on the ground only after the bring-up guide step (j) passes.

## 9. Differences from the archived wiring guide (ESP32 design)

Rule used: the firmware config wins. The old guide is archived (`archive/2026-12-06/docs/wiring_guide.md`) and is not edited.

| Item | Old wiring guide | Firmware / current docs (followed) |
|---|---|---|
| Controller | ESP32 boards (GPIO) | One Arduino Mega 2560 |
| Left PWM | GPIO 18 (RPWM), 19 (LPWM) | pins 5 (RPWM), 2 (LPWM) |
| Right PWM | GPIO 22 (RPWM), 23 (LPWM) | pins 6 (RPWM), 7 (LPWM) |
| Encoders | GPIO 35, 36, 39, 32 | none. Pins are not used. No wheel encoders |
| Servo pins | GPIO 25, 26, 27, 14, 12 (5 servos, wrist) | pins 22, 23, 24, 26 (25 unused: no wrist) |
| E-stop pin | GPIO 34, active low | pin 30, `INPUT_PULLUP`, HIGH = E-stop, driven by the NPN Q1 (2026-12-09; before that: NC switch to GND) |
| IMU I2C | GPIO 21 / 22, 3.3 V | pins 20 / 21, 5 V logic (level shifter if not tolerant) |
| Motors | 6x RMCS-5030, 4 A each | 6x Rhino IG32 (7.5 A max load each, stall not stated) |
| BTS7960 modules | 3 (dual) | 6 modules, one per motor, 2 PWM pairs (3 modules per pair) |
| Servos | 5x MG996R on 6.0 V | 5x RKI-1248 on 6.0 to 7.4 V, arm off in the PoC |
| Battery | 12.8 V 20 Ah | 12.8 V 12 Ah |
| Main fuse | 40 A | 30 A (BOM first choice; size OPEN: section 4.1) |
| Module fuse | 15 A per driver | 10 A per module (owner) |
| Servo buck fuse | 5 A | 10 A (BOM) |
| E-stop position | inline on the main feed, cuts everything | cuts the enable pins of the 6 modules only (hardware, no relay, no software; motors coast) |
| XT60 pairs | not used for the drive | 12 pairs (6 power leads, 6 motor leads) |
| Ultrasonic sensors | not in the old design | 5 sensors, pins 32 to 41, 5 V from the Mega 5V pin (**ASSUMED** model) |
| BNO085 power | 3.3 V board | Mega 3V3 pin, I2C through a level shifter |
| Pi supply | USB-PD port | own 4-cell battery shield on the Pi (owner, 2026-12-08) |
| Module logic 5 V | ESP32 board | separate logic buck (recommended), not the Mega pin. `VCC` always on; `R_EN` and `L_EN` on the switched net `EN-ESTOP` |
| Signal wire | 24 to 26 AWG shielded ribbon | not documented |

## 10. USB plan

![Figure 13: USB topology](diagrams/13_usb_topology.svg)

*Figure 13. Only the Mega and the RPLiDAR must be on USB. The BNO085 and the MTF-02P are not USB devices: they reach the Pi inside Mega frames.*

* udev rules (`tools/99-igvc-rover.rules`) give `/dev/ttyMEGA` and `/dev/ttyRPLIDAR`. See [Raspberry Pi setup](SETUP_RASPBERRY_PI.md).
* Which physical Pi port each device uses is **ASSUMED**: the repo does not say.
* A USB webcam adds load on the Pi USB bus. `CLAUDE.md` recommends the CSI camera for that reason. The second (downward) webcam adds a second load; mount it about 0.40 m ahead of `base_link`, 0.30 m high, tilted 35 degrees down (ASSUMED, see the [bring-up guide](BRINGUP_GUIDE.md) section 4.4a).

## 11. Wiring checks before power

Use section 8 steps 2 to 4 and steps (a) and (b) of the [bring-up guide](BRINGUP_GUIDE.md#10-step-by-step-bring-up-procedure). In short: no short between bus and star ground, each module `B+` has its 10 A fuse, no Mega pin touches the 12.8 V bus, the orange `5V-LOG` and yellow `EN-ESTOP` wires do not touch the Mega 5V pin or each other (except through the switch), pin 30 reads LOW with the switch released and HIGH when pressed. Run `python3 tools/wiring/check_wiring.py` after any change to `netlist.py`.

## 12. Open items and not confirmed

Owner to fill in or confirm:
* Pi battery shield model and cell type (section 4.3). Does it supply 5.1 V at 5 A with the LiDAR, camera and Mega on USB?
* The 6 BTS7960 modules and 6 inline 10 A fuses are in hand (owner confirmed 2026-12-08; the quotation listed 4 modules).
* Main fuse size (30 A first choice, OPEN). Motor stall and loaded current (measure).
* Logic 5 V: use buck 1 (reused from the Pi) set to 5.0 V, 2 A input fuse: both ASSUMED. Measured logic current.
* Fan-out bench result for 3 modules on one Mega pin (section 3.2).
* Module logic GND tied to `B-` on the board (meter).
* Module voltage range against 14.6 V (marking).
* Inline fuse type (slow-blow recommended), signal wire gauge, the motor-end plug make and the XT60 gender rule (section 5.2).
* Which physical wheel is front, middle, rear (mech team).
* E-stop (section 7): the rulebook wording (is a drive disable enough?), the `EN-ESTOP` reading with the switch open (below 0.8 V?), the enable input current of one module, the Q1 part, and the optional power-cut relay.
* The BNO085 breakout type (power and I2C level), the MTF-02P pin order and TX level, the ultrasonic sensor model and pin order.
* The divider bottom leg on `GND` (section 6) and the module `GND` to `B-` tie.

Not confirmed: no pin was measured on a board. The Mega firmware is not bench verified. The E-stop circuit, the 5 V and 3.3 V sources of the sensors, the level-shifter references, every colour except red/black, and the whole ultrasonic wiring are **ASSUMED** or **UNKNOWN**. `check_wiring.py` checks the netlist against `config.h` and against shorts. It does not prove that any wire was fitted correctly.

## 13. Netlist, checks and optimisation options

Files: `tools/wiring/netlist.py` (the design), `tools/wiring/gen_wiring.py` (writes Figures 7, 10, 14 and [WIRING_NETLIST.md](WIRING_NETLIST.md)), `tools/wiring/check_wiring.py` (pins against `config.h`, forbidden shorts, 12 XT60 pairs, current budgets).

```bash
python3 tools/wiring/check_wiring.py
python3 tools/wiring/gen_wiring.py
```

Options for the owner. NONE of them is decided or tested. Each one changes `netlist.py` first.

| ID | Option | Gain | Cost or risk | Verify first |
|---|---|---|---|---|
| O-1 | One control backbone perfboard near the Mega (screw terminals for `L_RPWM`, `L_LPWM`, `R_RPWM`, `R_LPWM`, `5V-LOG`, `EN-ESTOP`, `GND`; R_PD, R_B, Q1 on it) and 6 identical 5-wire leads, one per module | Removes about 14 WAGO splits and the two 5-wire H leads; one bad lead hits one module; the module can be unplugged | A perfboard and 6 plugs (JST-XH or Dupont, ND). The fan-out of 3 inputs per Mega pin stays | Fan-out bench check (section 3.2) |
| O-2 | XT30 instead of XT60 on the 6 motor leads (7.5 A max load) | Smaller and cheaper | The XT30 current rating was NOT checked and the motor stall current is UNKNOWN. XT60 is the safe default | XT30 data sheet, motor stall current |
| O-3 | Drop the 2 extra module `GND` wires per side: one 18 AWG wire from the Mega GND to the star stud instead | 5 fewer ground wires; the ground no longer relies on the module GND pin | Needs the module `GND` to `B-` tie confirmed first (step 4). Adds one more path between the Pi ground (USB) and the star stud: it already exists through the modules | Meter: GND to `B-` |
| O-4 | One 4-ch BSS138 level shifter (the BOM lists 2) instead of two 2-ch shifters | One board instead of two: SDA, SCL, MTF TX and one spare channel | A 4-ch board shares one `HV` and one `LV` reference: fine here (5 V and 3.3 V). The INVENTORY already owns two 2-ch boards, so it saves wiring, not money | None |
| O-5 | Skip the MTF-02P shifter: 3.3 V TX straight into Mega RX1 | One channel fewer | The ATmega2560 high level threshold is about 0.6 x Vcc = 3.0 V (from memory, **UNVERIFIED**): 0.3 V margin. Scope the signal first | Data sheet value, scope |
| O-6 | Feed the ultrasonic block and the MTF-02P from the logic buck (`5V-LOG`, through a small fuse or ferrite) instead of the Mega 5V pin | Takes about 0.1 A off the Pi USB | Sensor noise shares the module logic supply; the Mega 5V pin must stay unconnected to that net. The E-stop still does not switch it | Measure the logic buck current |
| O-7 | Ultrasonic leads: one 4-core cable per sensor with a JST-XH plug, or one shielded ribbon per side. Pins 32 to 41 are consecutive: TRIG, ECHO per sensor (32 TRIG, 33 ECHO, 34 TRIG, ...); this is the pin map of the Pi-tested `config.h` (2026-12-15) | Plug-and-play sensors | Cable length (about 1 m) and motor noise: keep away from motor leads. Do NOT share one TRIG for several sensors without a firmware change (the sweep pings one sensor at a time) | Echo waveform on the scope |
| O-8 | Optional power-cut relay (section 7) | A real power cut | Parts cost, one more failure point | Rulebook wording |
| O-9 | A buffer (74HC244 class) per side on the PWM lines | Clean edges for 3 inputs per pin | One more part per side | Fan-out bench check |
| O-10 | Fuse block (BOM optional) in place of 6 inline fuses | One place for all fuses | Money; the owner already has the inline fuses | None |
