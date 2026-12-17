# Wiring and Harness Guide

> **CHANGE 2026-12-15 (owner): the BNO085 and the MTF-02P are wired to the Raspberry Pi, NOT to the Mega.** BNO085: Pi 5 I2C bus 1 (pin 3 SDA, pin 5 SCL, 3.3 V logic, address 0x4A), read by `bno08x_driver` (rotation vector WITH magnetometer, owner 2026-12-15) and published on `/imu/data`. MTF-02P: Pi 5 UART0 (TX -> Pi pin 10 / GPIO15 RXD, optional RX <- Pi pin 8 / GPIO14 TXD, GND to Pi pin 6, device `/dev/ttyAMA0`, `dtparam=uart0=on`, 3.3 V logic, NO level shifter), read by `serial_bridge_node` (`flow_port`). The Mega keeps the motors, the ultrasonics, the E-stop, the battery divider and the arm; its firmware has `IMU_ENABLE 0` and `MICOLINK_ENABLE 0`, so the Mega sends no `0x20` and no `0x04` frame. Everything below that still shows the BNO085 on Mega pins 20/21 or the MTF-02P on Mega pin 19 (pin table, sections 5.5 and 7, netlist, figures 1, 11, 14) is **SUPERSEDED** and must be regenerated from `tools/wiring/netlist.py` (not done in this change). The Mega pins 18 to 21 are free. NOT bench-verified.

> **CHANGE 2026-12-17 (owner): the 6 BTS7960 modules are REPLACED by 2 Rhino MD20Amp single-channel motor drivers (Robokits), ONE per side.** The 3 motors of a side are wired in parallel on that driver's `MA` / `MB` outputs. Mega pins: left `PWM` 5, `DIR` 2; right `PWM` 6, `DIR` 7 (`PIN_LEFT_PWM`, `PIN_LEFT_DIR`, `PIN_RIGHT_PWM`, `PIN_RIGHT_DIR` in `config.h`). The separate 5 V logic buck is removed (the drivers make their own 5 V). The E-stop now feeds the `SLP` pins of both drivers. The sections below, the netlist and Figures 7, 10, 14 are updated (1 and 11: labels only). Figures 2, 4 and 12 are NOT: see the TODO list in section 12. The 6 BTS7960 modules are spare parts. **UNVERIFIED: the exact MD20Amp board page was not found.** The driver facts come from the Robokits RMCS-2313 manual and the Cytron MD20A data sheet. Items that depend on the board are marked UNVERIFIED. NOT bench-verified.

GUJCOST Robofest 6.0 rover. Raspberry Pi 5 + one Arduino Mega 2560 + 2 Rhino MD20Amp drivers (one per side, 3 motors each). This guide holds the wiring schematic, the Mega pin-out, the harness labels and wire tables, the ground plan, the USB plan and the team build procedure. A one-page workbench copy is in [WIRING_CARD.md](WIRING_CARD.md).

**Status.** Nothing here was wired or measured. Every pin comes from `firmware/mega_controller/include/config.h` (marked PROPOSED, not bench verified). Every value that no repo file confirms is marked **ASSUMED**. A value that is not in the repo and cannot be worked out is marked **UNKNOWN**: measure it or ask the owner. No pin was changed by the 2026-12-08 decision or by the 2026-12-09 redesign (E-stop, XT60 pairs, sensor wiring): the firmware is the same.

**Netlist.** The wiring is kept as one netlist, `tools/wiring/netlist.py`. Figure 10 (sheet 1), Figure 14 (sheet 2), Figure 7 (E-stop) and [WIRING_NETLIST.md](WIRING_NETLIST.md) (every net with every endpoint) are generated from it by `tools/wiring/gen_wiring.py`. `tools/wiring/check_wiring.py` checks it against `config.h` (pins), for shorts between nets that must stay apart, and for the 5 V and 3.3 V current budgets. To change the wiring: edit `netlist.py`, run the generator, run the checker. Section 13 lists the optimisation options.

**Owner decisions of 2026-12-08 (used in this file).**
* (SUPERSEDED 2026-12-17: one driver per side, see the change note at the top.) ONE BTS7960 module per motor: 6 modules for 6 motors. The owner has the 6 modules and 6 fuses of 10 A with inline holders. The 6 fuses are still used (one per motor lead). The 6 modules are now spare.
* The Raspberry Pi 5 is powered by its own battery shield / HAT with 4 cells (a UPS-style board on the Pi). The shield model and the cell type are not stated: fill them in (section 4.3). The Pi is a self-powered island. Its only link to the rover is USB.
* The LiFePO4 pack (4S2P IFR32650, 12.8 V nominal, 12.8 to 14.6 V, 12 Ah, 3C) is the MAIN MOTOR battery. It powers the motors and the rest of the rover, not the Pi.

**Design decisions of 2026-12-09 (used in this file; the owner asked for a cheaper E-stop and plug-and-play leads).**
* NO E-stop relay in the default build. The E-stop is a HARDWARE DRIVE DISABLE: one manual switch cuts the `SLP` pins of both drivers (since 2026-12-17; before that the enable pins of the 6 modules). No software is in that path. Section 7 gives the circuit, the limits and the fallback (power-cut relay).
* XT60 pairs: 6 motor leads (since 2026-12-17; the 6 power-lead pairs are gone, the drivers take the supply on screw terminals), plus the XT90-S at the battery. Gender rule (**ASSUMED** convention): the live source side is female, the load side is male.
* The Mega 5 V pin feeds the sensors only (5 ultrasonic, MTF-02P, level shifters). The BNO085 breakout is powered from the Mega 3V3 pin, which is safe for a 3.3 V board and for a 3 to 5 V board. The driver logic needs no supply from the rover: the driver makes its own 5 V (since 2026-12-17 there is no logic buck).

**Which source wins.** The firmware config wins over the old ESP32-era wiring guide (archived: `archive/2026-12-06/docs/wiring_guide.md`). Do not wire from the archived guide. Section 9 lists every difference.

Related: [guide index](README.md), [bring-up guide](BRINGUP_GUIDE.md) (power-on tests), [firmware setup](SETUP_FIRMWARE.md), [wiring card](WIRING_CARD.md).

## 1. Full wiring schematic

![Figure 10: power, drive and E-stop (sheet 1)](diagrams/10_full_wiring_schematic.svg)

*Figure 10, sheet 1. Power path, the 2 drivers (driver fuse, driver, `MA` / `MB`), the 6 motor rows (10 A fuse, XT60 pair, motor) and the E-stop circuit. Wires with the same net name are connected (`L_PWM`, `L_DIR`, `R_PWM`, `R_DIR`, `5V-DRV`, `EN-ESTOP`, `GND`). Dashed boxes are ASSUMED wiring, parts not bought, or parts that are off in the PoC.*

![Figure 14: Mega, sensors and sense inputs (sheet 2)](diagrams/14_mega_sensors_schematic.svg)

*Figure 14, sheet 2. The Mega pins, the 5 ultrasonic sensors, the BNO085 on I2C, the MTF-02P on UART, the battery divider, the pin-30 sense input, USB and the 5 V / 3.3 V current budget. Net names on both sheets are the same.*

How to read them:
* Thick line = battery or buck power. Thin line = signal. Grey line = USB.
* The arm servos and their rail are drawn, but the PoC runs without the arm (owner decision, `arm_enabled` false). Leave the servo buck unconnected for the PoC.
* The E-stop (Figure 7, section 7) puts the 2 drivers to sleep only. The Pi, the Mega and the sensors stay powered. There is no relay in the default build. The circuit is **ASSUMED** and not bench tested.
* Every net with every endpoint is also in [WIRING_NETLIST.md](WIRING_NETLIST.md).

Power tree and one-side wiring:

![Figure 2: power tree](diagrams/02_power_tree.svg)

*Figure 2. Power tree (TODO: still shows the BTS7960 modules and the logic buck; use Figure 10). The motor battery is on the left. The Pi island is at the bottom.*

> **TODO (not updated 2026-12-17): Figure 4 still shows the old BTS7960 channel.** Figure 10 (sheet 1) is the correct drawing of one side.

![Figure 4: one side, Mega to 3 modules (OLD, BTS7960)](diagrams/04_bts7960_channel.svg)

*Figure 4. OLD design (BTS7960). Do not wire from it.*

## 2. Mega pin-out

![Figure 11: Mega pin-out](diagrams/11_mega_pinout.svg)

*Figure 11. The Mega pin-out of the first design (2026-12-06; motor pin labels edited 2026-12-17). The ultrasonic pins 32 to 41 are not drawn there: Figure 14 (sheet 2) and the table below are the complete list.*

| Pin | Direction | Function | Firmware name | Notes |
|---|---|---|---|---|
| 0, 1 | both | USB link to the Pi | `Serial` | 115200 8N1. Not a wiring point: the USB-B jack |
| 2 | out | Left driver `DIR` | `PIN_LEFT_DIR` | plain digital output. LOW = forward (`LEFT_DIR_FORWARD_LEVEL`) |
| 5 | out | Left driver `PWM` | `PIN_LEFT_PWM` | OC3A, 20 kHz |
| 6 | out | Right driver `PWM` | `PIN_RIGHT_PWM` | OC4A, 20 kHz |
| 7 | out | Right driver `DIR` | `PIN_RIGHT_DIR` | plain digital output. LOW = forward (`RIGHT_DIR_FORWARD_LEVEL`) |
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
| 5V | | Mega 5 V pin | | Net `5V-SENS`: 5 ultrasonic sensors, MTF-02P, level-shifter high sides, 100 uF. It does NOT feed the drivers (section 3.3) and it is NOT the net `5V-DRV` |
| 3V3 | | Mega 3.3 V pin | | Net `3V3`: BNO085 `VIN` and the low-side reference of both level shifters. Arduino figure 50 mA maximum (**ASSUMED**, not checked in the repo) |
| GND | | Mega GND | | Net `GND`: joins the `CTL_GND` pin of both drivers through leads H-L and H-R, and every sensor ground |

Rules from `config.h` (do not break them when you re-wire):
* Keep motor PWM off pins 44 to 46 (Servo library, Timer5) and off pins 4 and 13 (Timer0, `millis()`).
* Mega pins are 5 V logic and drive signal inputs only. Never power a load from a pin.
* Pins 14 to 17 are free (USART3 and USART2).

## 3. Drive wiring: 2 drivers, one per side

### 3.1 Which motor is where

Left is +y of `base_link`. Front is +x. Wheel names are the URDF names used in `BRINGUP_GUIDE.md` section 3.2. Which physical wheel is "front-left" must be written on the chassis by the mech team (**ASSUMED**: the repo has no photo or drawing of the real wheel order).

| Motor | Side | Position | URDF wheel | Driver | Mega pins (per driver) | Control lead | Motor lead |
|---|---|---|---|---|---|---|---|
| L1 | left | front | `wheel_fl` | `DRV_L` | 5 (`PWM`), 2 (`DIR`) | H-L | M-L1 |
| L2 | left | middle | `wheel_ml` | `DRV_L` | 5, 2 | H-L | M-L2 |
| L3 | left | rear | `wheel_rl` | `DRV_L` | 5, 2 | H-L | M-L3 |
| R1 | right | front | `wheel_fr` | `DRV_R` | 6 (`PWM`), 7 (`DIR`) | H-R | M-R1 |
| R2 | right | middle | `wheel_mr` | `DRV_R` | 6, 7 | H-R | M-R2 |
| R3 | right | rear | `wheel_rr` | `DRV_R` | 6, 7 | H-R | M-R3 |

All motors of a side get the same duty (open loop, no encoders). The 3 motors of a side are in PARALLEL on the `MA` / `MB` outputs of one driver. Each motor lead has its own 10 A inline fuse (the 6 fuses the owner already has).

### 3.2 Driver facts (Robokits RMCS-2313 manual and Cytron MD20A data sheet; the MD20Amp page was NOT found)

| Item | Value | Status |
|---|---|---|
| Control header | `GND`, `5V` (5 V OUTPUT of the driver), `PWM`, `SLP`, `DIR` | **UNVERIFIED** for the owner's board (the Cytron MD20A has only `DIR`, `PWM`, `GND`) |
| Inputs | 0 to 5 V logic, sign-magnitude: `PWM` high = drive, `PWM` low = BRAKE. `DIR` low = `MA` +, `MB` - | manual / data sheet |
| PWM frequency | DC to 20 kHz. The firmware uses 20 kHz (`PWM_TOP` 400) | manual / data sheet |
| `SLP` | active-low sleep, motor free. The vendor Arduino example drives it HIGH to run | semantics **UNVERIFIED** |
| Supply | 6 to 30 V. NO reverse-polarity protection | manual |
| Current | 20 A continuous, 60 A peak | manual |
| Current limiter | DIP switches `S1`, `S2`: both OFF = 60 A, `S1` ON = 40 A, both ON = 16 A. The limiter CHOPS the PWM at the limit. It does not latch off | **UNVERIFIED** for the MD20Amp (DIP meaning from the RMCS-2313 manual) |
| Indicators | `OC` LED, `FAULT` LED (undervoltage). No fault output pin | manual |

**Current risk.** One driver carries 3 motors: 3 x 7.5 A = **22.5 A at max load**, above the 20 A continuous rating. Normal running is much lower (flat ground about 9 A for all 6 motors, `BOM_FINAL.md` section 4). Stall current is **not stated**. A stalled side hits the limiter (60 A default) or blows a 10 A motor fuse first (3 x 10 A = 30 A on the driver fuse). Cool the drivers (heat sink, airflow) and measure the real current before you trust it. Owner decides: DIP setting, driver fuse size.

**Brake, not coast.** With `PWM` low (0 % duty) the driver BRAKES the motors (both outputs low). With the BTS7960 the motors coasted. The 500 ms watchdog (duty 0) therefore brakes. Only the `SLP` E-stop path frees the motors (**UNVERIFIED**).

### 3.3 Logic 5 V: the drivers make their own

The drivers do not need a 5 V supply from the rover. The `5V` pin of the left driver is an OUTPUT. It feeds the E-stop switch `COM` only (net `5V-DRV`). The logic buck of the earlier design is removed. Never join two 5 V nets:

| Net | Source | Feeds | Switched by the E-stop? |
|---|---|---|---|
| `5V-DRV` | `5V` pin of `DRV_L` (output) | E-stop switch `COM` | no |
| `EN-ESTOP` | `5V-DRV` through the E-stop switch (section 7) | `SLP` of `DRV_L` and `DRV_R`, R_PD, R_B | YES |
| `5V-SENS` | Mega 5 V pin (from the Pi USB) | 5 ultrasonic sensors, MTF-02P, level-shifter high sides | no |
| `3V3` | Mega 3V3 pin | BNO085 `VIN`, level-shifter low sides | no |
* Current the driver `5V` pin can supply: **UNKNOWN**. The load is `SLP` of 2 drivers plus R_PD and R_B (10 k each, about 1.5 mA in total at 5 V, **ASSUMED**; `SLP` input current is **UNKNOWN**). Measure `5V-DRV` with everything connected.
* The `5V-DRV` net exists only while `DRV_L` has battery power. If `DRV_L` loses power (its fuse blows), `EN-ESTOP` goes low and BOTH drivers sleep. That is a safe failure.
* The right driver `5V` pin stays open (OPEN_PINS in the netlist).
* The Mega 5 V pin is not connected to any driver. Never join `5V-DRV` to the Mega 5 V pin: two 5 V sources in parallel.

### 3.4 Pin table of one MD20Amp driver

Pin order and names on the header differ between boards: read the silk screen (**UNVERIFIED**).

| Driver pin | Wire | Goes to | Notes |
|---|---|---|---|
| `PWM` | green, lead H-L or H-R | Mega pin 5 (left) or 6 (right) | 20 kHz. Direct, one driver per Mega pin |
| `DIR` | blue, lead H-L or H-R | Mega pin 2 (left) or 7 (right) | LOW = `MA` +, `MB` - (forward by default) |
| `SLP` | yellow | net `EN-ESTOP` | switched by the E-stop. If the board has no `SLP` pin, see the fallback in section 7 |
| `5V` | orange (left only) | E-stop switch `COM` (net `5V-DRV`) | right driver: leave open |
| control `GND` | black, lead H-L or H-R | Mega GND | logic ground. Tied to the power `GND` on the board (**ASSUMED**, meter it) |
| `VCC` (power) | red 12 AWG, lead P-L or P-R | BUS+ bar through the driver fuse (30 A RECOMMENDED) | NO reverse-polarity protection: check polarity before power |
| `GND` (power) | black 12 AWG | star ground stud | short lead |
| `MA` | red 12 AWG | junction block, then one 14 AWG lead and one 10 A fuse per motor `+` | |
| `MB` | black 12 AWG | junction block, then one 14 AWG lead per motor `-` | twisted with the `MA` lead |

## 4. Power

### 4.1 Motor side: fuse chain

Motor battery (+) -> XT90-S -> main fuse -> master switch -> BUS+ bar -> one driver fuse per driver (RECOMMENDED 30 A, owner decides) -> driver `VCC`. Driver `GND` goes to the star ground stud. Battery minus goes to the same stud. From each driver `MA` (through a junction block) one 10 A inline fuse and one XT60 pair per motor lead; `MB` goes to the motors through the same XT60 pairs. There is NO relay in this chain in the default build (section 7).

| Item | Value | Basis |
|---|---|---|
| Motor battery | 12.8 V nominal, 12.8 to 14.6 V, 12 Ah, 3C = 36 A continuous, 10 V cutoff, BMS 40 A | INVENTORY section 1, BOM section 5 |
| Main fuse | 30 A is the BOM first choice. **Size is OPEN** (BOM section 4) | arithmetic below |
| Driver fuse | 30 A RECOMMENDED (**ASSUMED**; 3 x 7.5 A = 22.5 A at max load). Owner decides | this change |
| Fuse per motor | 10 A, inline holder (owner has 6), on each motor lead from `MA` | owner, 2026-12-08 |
| Motor | 7.5 A max load. Stall current is **not stated** | INVENTORY section 1 |
| Wire | 12 AWG battery to bus, bus to driver and driver to junction. 14 AWG junction to motors | BOM section 4 |

Main fuse arithmetic (model values from `BOM_FINAL.md` section 4, marked [E]):
* All 6 motors at max load: 6 x 7.5 A = **45 A**. This is above the pack rating of 36 A (3C), above the BMS limit of 40 A, and above a 30 A fuse. Per driver: 22.5 A, above the 20 A continuous rating of the driver.
* Normal driving draws far less: flat about 9 A, 30 deg ramp about 25.7 A, 50 deg ramp about 36.9 A [E]. The Pi is not on this bus.
* 30 A holds a 30 deg ramp (25.7 A) and trips on a long 50 deg climb (36.9 A). The size stays **OPEN**: the owner decides after the real motor current is measured.
* The driver fuses (2 x 30 A) add up to 60 A. That is normal: the main fuse protects the trunk, the driver fuses protect each driver lead.
* 10 A is 1.33 x the 7.5 A max load of one motor. Stall current is unknown, so a stalled wheel may blow the fuse. That is the intended safe failure. If a fuse blows during normal driving, measure the motor current before you fit a bigger fuse.
* Battery voltage limit: a full pack is 14.6 V. The driver range is 6 to 30 V (manual): 14.6 V is inside it. The motor rating is 12 V (14.6 V is 22 % above it; `INVENTORY_FINAL.md` section 5 lists a duty cap as a follow-up).
* The driver has NO reverse-polarity protection. A reversed battery lead destroys it. Mark the polarity on the leads and check with a meter before the first power-on.

Other branches on the main bus (after the master switch):

| Branch | Fuse | Note |
|---|---|---|
| Driver supply, left and right | 30 A each (RECOMMENDED) | one lead per driver |
| Servo buck | 10 A (BOM) | arm is OFF in the PoC: leave it open |
| Battery divider tap (A1) | none (100 k top resistor) | Figure 3 |

The BOM 6-way fuse block is not needed: the owner fuses are inline. Fuse type of the inline holders (blade or glass) is not stated: **UNKNOWN**. The type of the 30 A driver fuse is **OPEN**.

### 4.2 Rail terminals

* Star ground stud or 60 A bus bar: battery minus (through the XT90-S), 2 driver `GND` leads (12 AWG), servo buck minus, rail capacitor and TVS = about 6 to 8 positions. Check the bar has enough positions (**ASSUMED**: the BOM lists 2 bars).
* BUS+ bar: master switch output, 2 driver fuses, the servo buck fuse (arm off), the divider top resistor, the 2200 uF capacitor and the TVS = 6 positions. Use the second BOM bus bar (**ASSUMED**).
* Motor junction blocks: one `MA` and one `MB` block per side (4 blocks, 4 conductors each: 1 in, 3 out). Rate them for 25 A or more (**ASSUMED**; 22.5 A at max load). A WAGO 221 rating was NOT checked: pick the part and read its rating.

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
* The E-stop cannot cut the Pi: it only switches the driver `SLP` pins, and the Pi has no connection to them.
* The shield's own switch and charging are the Pi team's items.

## 5. Harness: labels, connectors, colours, wires

Print each ID on heat-shrink labels at BOTH ends of every lead. The colour code is **ASSUMED** (the repo documents only red and black for 12 and 14 AWG silicone): use it, and write it on the card.

| Signal | Colour |
|---|---|
| `PWM` | green |
| `DIR` | blue |
| `5V-DRV` (left driver `5V` pin) | orange |
| `EN-ESTOP` (`SLP`) | yellow |
| signal / logic GND | black (thin) |
| power plus, `MA` | red (12 AWG, 14 AWG at the motors) |
| power minus, `MB` | black (12 AWG, 14 AWG at the motors) |

Connectors: only the types in `BOM_FINAL.md` section 7 and `INVENTORY_FINAL.md` are used. A plug that is not in them is marked ND (not documented).

### 5.1 Control harness (Mega to drivers)

One lead per side with 3 wires (green `PWM`, blue `DIR`, black `GND`). The yellow `SLP` wire of each driver goes to the E-stop circuit (`EN-ESTOP`, section 7). The orange wire (`5V-DRV`) exists on the LEFT driver only. NONE of them goes to the Mega 5V pin.

| ID | Wires | From | To | Connector | Gauge |
|---|---|---|---|---|---|
| H-L | green, blue, black (+ yellow `SLP`, orange `5V`) | Mega pin 5, pin 2, GND (yellow: node `EN-ESTOP`; orange: switch `COM`) | `DRV_L` header | Mega end: Dupont or the Mega screw-terminal shield. Driver end: the header plug or screw terminal of the board (**UNVERIFIED**: read the board) | ND |
| H-R | green, blue, black (+ yellow `SLP`) | Mega pin 6, pin 7, GND (yellow: node `EN-ESTOP`) | `DRV_R` header | same | ND |

There are no fan-out splits any more: each Mega pin drives ONE driver input. The nodes `EN-ESTOP` (switch `NC`, 2 `SLP` wires, R_PD, R_B = 5 conductors) and `GND` (Mega GND, 2 `CTL_GND` leads, Q1 emitter, R_PD, divider, sensor block = about 8 conductors) still need WAGO joints (**ASSUMED** count).

### 5.2 Power leads (rail to driver)

| ID | From | To | Wires | Connector | Gauge |
|---|---|---|---|---|---|
| P-L | BUS+ bar (red, through the driver fuse `F_DRV_L`), star ground stud (black) | `DRV_L` `VCC` and `GND` | red + black twin | ring terminals at the bars, ferrules in the driver screw terminals. No XT60 in the power lead (**ASSUMED**; the owner may add one) | 12 AWG |
| P-R | same | `DRV_R` `VCC` and `GND` | red + black twin | same | 12 AWG |

The XT60 power-lead pairs of the BTS7960 design (P-L1 to P-R3) are gone. Check the polarity at the driver terminals: the driver has NO reverse-polarity protection.

### 5.3 Motor leads (driver to motor)

| ID | From | To | Wires | Connector | Gauge |
|---|---|---|---|---|---|
| L-MA, L-MB | `DRV_L` `MA`, `MB` | junction blocks of the left side | red + black, twisted | ferrules at the driver | 12 AWG |
| R-MA, R-MB | `DRV_R` `MA`, `MB` | junction blocks of the right side | red + black, twisted | same | 12 AWG |
| M-L1, M-L2, M-L3 | junction `MA` (through the 10 A fuse `F_L1` to `F_L3`), junction `MB` | left front, middle, rear motor | red + black, twisted | one XT60 pair per lead: female half on the driver side, male half on the motor side (**ASSUMED** rule). `MA` on the `+` pole | 14 AWG |
| M-R1, M-R2, M-R3 | junction `MA` (through `F_R1` to `F_R3`), junction `MB` | right front, middle, rear motor | red + black, twisted | same | 14 AWG |

XT60 count: 6 motor leads = 6 pairs (12 housings), plus the XT90-S. The BOM buys 14 pairs: 8 spare.

Put 0.1 uF across each motor at the motor end. Keep signal wires 5 cm from motor leads. A side that runs backwards is fixed by swapping `MA` and `MB` at that DRIVER (or swapping the motor leads). **Never swap the Mega wires.** If only ONE wheel runs backwards, swap its own motor leads (re-solder the motor-side plug). Do the direction test (section 8 step 9) with the motor-side plugs only pushed on, and solder the plug last.

### 5.4 Other power cables

| ID | From | To | Signal | Gauge | Connector | Colour |
|---|---|---|---|---|---|---|
| P1 | Battery + | Main fuse (via XT90-S) | +12.8 V | 12 AWG | XT90-S anti-spark | red |
| P2 | Main fuse | Master switch, then main bus | +12.8 V | 12 AWG | ring terminals or ferrules | red |
| P3 | Battery - | Star ground stud | 0 V | 12 AWG | ring terminal | black |
| P4 | (not used: the E-stop relay was removed 2026-12-09) | The BUS+ bar IS the main bus. It feeds the 2 driver fuses directly | +12.8 V | | | |
| P8, P9 | (not used: the logic buck was removed 2026-12-17) | | | | | |
| P10 | Main bus | Fuse 10 A, then servo buck input (arm off) | +12.8 V | 16 AWG | XT60 pair (**ASSUMED**) | red |
| P11 | Servo buck output (+2200 uF) | Servos (5) | +6.0 to 7.4 V | 14 AWG | ND | red / black (**ASSUMED**) |
| P12 | Bus | Divider top resistor R1 (100 k) | +12.8 V sense | ND | ND | ASSUMED |
| P13 | `DRV_L` `5V` pin (net `5V-DRV`) | E-stop switch `COM`; switch `NC` to node `EN-ESTOP` (yellow wires of H-L and H-R, R_PD, R_B) | +5 V, mA | ND | screw terminal or WAGO | orange to the switch, yellow after it (**ASSUMED**, section 7) |
| P14 | Mega 5V pin | WAGO block `5V-SENS`: 5 ultrasonic `VCC`, MTF-02P 5 V, level-shifter `HV` pins, 100 uF | +5 V, about 0.2 A | ND | WAGO | red |
| P15 | Mega 3V3 pin | BNO085 `VIN`, level-shifter `LV` pins | +3.3 V, mA | ND | JST-SH lead (Qwiic) | ASSUMED |

The Pi has no cable here: its supply is the shield (section 4.3).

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
* The Pi has its own battery. Its 0 V reaches the rover through ONE path only: the USB cable U1 to the Mega GND. From the Mega GND the path goes through leads H-L and H-R to the driver control `GND` pins, and from each driver (if its control `GND` is tied to its power `GND` on the board: **ASSUMED**, check with a meter) through the 12 AWG power `GND` lead to the star stud and the motor battery minus.
* Do NOT add a second ground wire between the Pi battery and the motor battery. It makes a ground loop. Add one only if a measurement shows a floating or noisy ground, and then only after you ask the owner.
* The `GND` wire of H-L and H-R carries logic current only. The motor current returns through the driver power `GND` to the stud, with a short 12 AWG lead. Use the two driver `GND` leads of equal length.
* Divider bottom leg: the design of 2026-12-09 returns it to the Mega GND (the ADC reference ground), so it is on the net `GND`. Figure 3 (older) draws it at the star stud. **ASSUMED** decision: the owner confirms. The difference is the voltage drop on the driver `GND` leads (tens of mV, under 1 % of the reading).
* `EN-ESTOP` is referenced to the net `GND` through R_PD, and Q1 emitter is on `GND`. Both are on the logic ground, with the driver control `GND` pins.
* Pin 30 reads Q1. If the driver control `GND` to power `GND` tie is NOT there (meter, section 8 step 4), the logic ground floats: stop and ask. Option O-3 in section 13 adds a dedicated ground wire.
* Noise rules (from the archived ESP32-era guide, section 4; they still hold): 0.1 uF across each motor, twisted motor leads, signal and I2C wires 5 cm from motor leads.

## 7. E-stop wiring (hardware drive disable through `SLP`, no relay)

Decision of 2026-12-09 (owner: the relay is too expensive, the E-stop must be manual with no software), moved to the driver `SLP` pins on 2026-12-17. The circuit is **ASSUMED** and NOT bench tested. Figure 7 shows it with a truth table; Figure 10 shows it in place.

![Figure 7: E-stop hardware path](diagrams/07_estop_loop.svg)

**Circuit.**
1. The `5V` pin of the LEFT driver (net `5V-DRV`) goes to the `COM` pin of the mushroom switch. The switch `NC` pin makes the net `EN-ESTOP`. Healthy = switch closed = `EN-ESTOP` is 5 V.
2. `EN-ESTOP` goes (yellow wires) to the `SLP` pin of BOTH drivers. A 10 k pull-down (R_PD) to `GND` holds it low when the switch is open.
3. Sense for the firmware: `EN-ESTOP` goes through R_B (10 k) to the base of an NPN transistor Q1 (2N2222 or BC547 class, **ASSUMED**). The emitter is on `GND`. The collector goes to Mega pin 30 (internal pull-up). Healthy: Q1 on, pin 30 LOW. Pressed, wire cut or `DRV_L` unpowered: Q1 off, pin 30 HIGH = E-stop. These are the levels the firmware expects (`ESTOP_ACTIVE_LEVEL HIGH`): no firmware change. The `NO` pin of the switch is not used.
4. The Mega zeroes its PWM and latches when pin 30 is HIGH, as before. The hardware path does not depend on that.

**UNVERIFIED (board dependent).**
* That the owner's MD20Amp has an `SLP` pin. The RMCS-2313 manual lists it. The Cytron MD20A has none.
* That `SLP` low really frees the motor (active-low sleep, semantics not confirmed for this board; the vendor example drives `SLP` HIGH to run).
* That `SLP` is a 5 V input with a pull-up or pull-down that does not fight R_PD (10 k). Measure `EN-ESTOP` with the switch open: below 0.8 V (**UNVERIFIED** limit).
* That the driver `5V` pin can supply the few mA of the E-stop circuit.

**FALLBACK if the board has no `SLP` pin (owner decides).** The E-stop must open the motor battery feed: one relay or contactor rated 40 A or more in the BUS+ feed of the two driver fuses (not in the feed of the servo buck or the divider). Coil from the BUS+ bar to the drain of a logic-level MOSFET or NPN, the gate/base driven by the E-stop circuit, with a 1N4007 across the coil (cathode to +). The two SRA-12VDC-CL 20 A relays of the INVENTORY are too small for the 45 A worst-case trunk: one per side (22.5 A, same as one driver at max load) is marginal. See `INVENTORY_FINAL.md` section 3. With the relay, the `5V-DRV` source is dead when the relay opens: use the Mega 5V pin only through a separate, decided supply; do not guess it.

**What it does and does not do.**
* Does: with `EN-ESTOP` low, both drivers sleep. The Mega, the Pi or a software fault cannot re-enable it. A cut wire to the switch or a dead `DRV_L` gives the same result (fails safe). Switch current is a few mA, so a small signal switch is enough (INVENTORY: 16 mm latching 3-pin, rated as a signal switch).
* Does NOT brake (UNVERIFIED: the motors should be free). On a slope the rover can roll. With `PWM` low and `SLP` high the driver brakes.
* Does NOT cut battery power. `VCC`, `MA` and `MB` stay live. If a driver output stage fails shorted, that motor can keep running with `SLP` low. A power-cut relay would stop it.
* Does NOT cut the Pi, the Mega or the sensors: they stay on, so `estop` is still reported.
* Check the rulebook. The Robofest 6.0 / IGVC E-stop wording was NOT read for this design. If it needs a power cut, use the fallback above.

**Bench items (needs a multimeter, no motor power).**
* With the switch open, `EN-ESTOP` must read below 0.8 V (**UNVERIFIED** limit).
* `SLP` input current of one driver: **UNKNOWN**. Measure `5V-DRV` with the switch closed and both `SLP` connected.
* With the switch open and the Mega sending PWM, `MA` to `MB` of each driver must read about 0 V (motor not driven).
* Old guide: the E-stop sat inline on the main feed and cut everything, including the Pi. The Pi has its own battery shield and is not on the rover bus: the E-stop cannot cut it.

## 8. Team build procedure (power OFF until step 5)

Needs: the printed [wiring card](WIRING_CARD.md), a multimeter, the 2 drivers, the 2 driver fuses (30 A), the 6 motor fuses (10 A) and holders, the labels. Two people. The robot has its wheels OFF the ground for steps 5 to 11 (put it on a stand). Fuses are OUT until the step says to insert them. Stop at the first fail.

1. **Labels and layout.** Label all leads H-L, H-R, P-L, P-R, L-MA, L-MB, R-MA, R-MB, M-L1 to M-R3 at both ends. Mount the 2 drivers and write DRV_L and DRV_R on them. Fit the star ground stud and the BUS+ bar. Read the driver marking: the voltage range must cover 14.6 V. Read the DIP switches `S1`, `S2` and write the setting on the card (UNVERIFIED meaning).
2. **Power leads and rails (battery disconnected, main fuse out).** Build P-L and P-R: red through the driver fuse holder (fuse OUT) at the BUS+ bar to the driver `VCC`; black to the star stud from the driver `GND`. Build P1 to P3 (P4 is not used). Check: ring terminals tight, no bare copper, polarity correct (NO reverse protection on the driver).
3. **Motor and control leads.** Build L-MA, L-MB, R-MA, R-MB and M-L1 to M-R3 (twisted, 10 A fuse in each M lead, 0.1 uF at the motor; XT60 on the driver side, motor-side plug NOT soldered yet: step 9). Build H-L and H-R. Build the E-stop circuit (section 7): switch, R_PD, R_B, Q1. Check: the orange and yellow wires do NOT reach the Mega 5V pin.
4. **Continuity checks (power OFF, all fuses out). Write each result on the card.**
   * Battery + to star stud: open (no short). BUS+ bar to star stud: open.
   * Each P lead: the red wire at the fuse holder reads to the driver `VCC`; the black wire reads to the star stud and to the driver `GND`. `VCC` to `GND` of each driver: open.
   * Each H lead: green reaches `PWM` of its driver and the Mega pin (5 left, 6 right). Blue reaches `DIR` and pin 2 (left) or 7 (right). Black reaches the control `GND` and Mega GND. Green to blue to black: no short. PWM and DIR must NOT be on the same node.
   * Orange: reaches the `5V` pin of `DRV_L` and the switch `COM` only. Orange to Mega 5V pin: open. Orange to black: open.
   * Yellow: reaches `SLP` of both drivers, the switch `NC`, R_PD and R_B. Yellow to Mega 5V pin: open. Yellow to black: open (R_PD is 10 k: read the resistor, not 0 ohm). Yellow to orange: closed with the switch released, open when pressed.
   * Driver control `GND` to power `GND` of the same driver: closed (the ASSUMED internal tie). Write the result on the card. If it is open, stop.
   * Ultrasonic leads: each `VCC` reaches the `5V-SENS` block, each `GND` reaches Mega GND, `TRIG` and `ECHO` reach the right pins (32/33, 34/35, 36/37, 38/39, 40/41). `5V-SENS` to `5V-DRV`: open. `5V-SENS` to Mega 3V3: open.
   * BNO085: see the change note of 2026-12-15 at the top (on the Pi I2C). The Mega pins 20, 21 stay open.
   * Left lead to right lead: green-left to green-right open (different pins).
   * M leads: `MA` and `MB` of each driver reach the right motors and are not shorted to each other or to the driver `GND`. Left `MA` to right `MA`: open.
   * Mega pin 30 (with Q1 NOT yet powered): open to GND. The pin 30 level is checked in step 5.
5. **Driver power, no motors.** Do NOT insert the 10 A motor fuses. Check polarity again. Insert the main fuse and the driver fuses, close the master switch. Measure `VCC` to `GND` at each driver (12.2 to 13.2 V). Measure the `5V` pin of `DRV_L`: 5 V (**UNVERIFIED**). With the E-stop released: `EN-ESTOP` reads 5 V and pin 30 reads LOW (Q1 on). Press the E-stop: `EN-ESTOP` reads below 0.8 V (**UNVERIFIED** limit) and pin 30 reads HIGH. Measure `5V-SENS` (5 V) and `3V3` (3.3 V) with the Mega on USB. Switch off.
6. **Mega and link.** Power the Pi from its shield. Connect USB U1. Flash and check the link (bring-up guide step (c)). Measure the PWM at the driver `PWM` pin: 20 kHz, 0 to 5 V, clean edges.
7. **Rail check.** Switch the master switch on, E-stop released. Measure the BUS+ bar 12.2 to 13.2 V (LiFePO4). Switch off.
8. **First power, one motor at a time.** Start only the drivers (`bench.launch.py`, bring-up guide step (i)). Insert the 10 A fuse of motor L1 only. Switch on. Publish a slow command with a second person at the E-stop:
   `ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"`
   Motor L1 wheel must turn. Wheel forward = the front of the rover moves forward. Stop with Ctrl-C and the E-stop. Repeat for L2, L3, R1, R2, R3 (insert one more fuse each time, keep the earlier ones). Watch the `OC` and `FAULT` LEDs. Touch the drivers after 2 minutes: stop if too hot.
9. **Per-side direction test** (the table of bring-up guide step (i)). Fuses of all 6 motors in, wheels in the air:

   | Test | Command (10 Hz) | Expected |
   |---|---|---|
   | Both forward | `{linear: {x: 0.1}}` | all 6 wheels forward |
   | Both backward | `{linear: {x: -0.1}}` | all 6 wheels backward |
   | Right side only | `{linear: {x: 0.1}, angular: {z: 0.306}}` | right 3 wheels only |
   | Left side only | `{linear: {x: 0.1}, angular: {z: -0.306}}` | left 3 wheels only |
   | Spin left | `{angular: {z: 0.5}}` | left backward, right forward |

   If a whole side runs backwards: switch off, swap `MA` and `MB` at THAT driver (or swap the leads of its 3 motors). If only ONE wheel of a side runs backwards: swap the leads of that motor only (re-solder its motor-side plug). Solder the motor-side plugs only after this test passes. **Never swap the Mega wires** (`PWM`, `DIR`): the firmware and the planner expect `DIR` low = forward (`LEFT_DIR_FORWARD_LEVEL`, `RIGHT_DIR_FORWARD_LEVEL` in `config.h`; the owner may flip them in firmware instead, but the preferred fix is `MA` / `MB`). Mirrored motors on the two sides are normal: they often need opposite `MA` and `MB`.
   If one wheel does not turn: check its 10 A fuse, the `PWM` and `DIR` at its driver, the `SLP` level (must be 5 V), `VCC` and `GND`, the `FAULT` LED (undervoltage), and the DIP current limit.
10. **E-stop test** (bring-up guide step (d)): command a slow forward move, press the E-stop: all 6 wheels stop driving at once (UNVERIFIED: they should be free; the Mega also zeroes the PWM, which brakes) and `estop` is `true`. Meter: `EN-ESTOP` below 0.8 V, pin 30 HIGH, `MA` to `MB` of each driver about 0 V. Release: it stays latched in the firmware. Clear with `true` then `false` on `/estop`. Then test the cut-wire cases with the wheels in the air: unplug the yellow wire at the switch (all wheels stop); remove the fuse of `DRV_L` (both drivers must stop: `5V-DRV` is gone). Test the 500 ms watchdog: Ctrl-C the publisher, the wheels stop within 0.5 s. Check that the Pi and the Mega stay on when the E-stop is pressed. If a wheel keeps turning with the switch open while the Mega is held in E-stop, the `SLP` path does not work on this board: use the fallback of section 7.
11. **Close up.** Sign the card. Put the wheels on the ground only after the bring-up guide step (j) passes.

## 9. Differences from the archived wiring guide (ESP32 design)

Rule used: the firmware config wins. The old guide is archived (`archive/2026-12-06/docs/wiring_guide.md`) and is not edited.

| Item | Old wiring guide | Firmware / current docs (followed) |
|---|---|---|
| Controller | ESP32 boards (GPIO) | One Arduino Mega 2560 |
| Left drive | GPIO 18 (RPWM), 19 (LPWM) | pins 5 (`PWM`), 2 (`DIR`) of `DRV_L` |
| Right drive | GPIO 22 (RPWM), 23 (LPWM) | pins 6 (`PWM`), 7 (`DIR`) of `DRV_R` |
| Encoders | GPIO 35, 36, 39, 32 | none. Pins are not used. No wheel encoders |
| Servo pins | GPIO 25, 26, 27, 14, 12 (5 servos, wrist) | pins 22, 23, 24, 26 (25 unused: no wrist) |
| E-stop pin | GPIO 34, active low | pin 30, `INPUT_PULLUP`, HIGH = E-stop, driven by the NPN Q1 (2026-12-09; before that: NC switch to GND) |
| IMU I2C | GPIO 21 / 22, 3.3 V | pins 20 / 21, 5 V logic (level shifter if not tolerant) |
| Motors | 6x RMCS-5030, 4 A each | 6x Rhino IG32 (7.5 A max load each, stall not stated) |
| Motor drivers | 3 BTS7960 (dual) | 2 Rhino MD20Amp, one per side, 3 motors in parallel on each (2026-12-17; 6 BTS7960 are spare) |
| Servos | 5x MG996R on 6.0 V | 5x RKI-1248 on 6.0 to 7.4 V, arm off in the PoC |
| Battery | 12.8 V 20 Ah | 12.8 V 12 Ah |
| Main fuse | 40 A | 30 A (BOM first choice; size OPEN: section 4.1) |
| Driver / motor fuse | 15 A per driver | 30 A per driver (RECOMMENDED) + 10 A per motor lead (owner) |
| Servo buck fuse | 5 A | 10 A (BOM) |
| E-stop position | inline on the main feed, cuts everything | puts the 2 drivers to sleep through `SLP` (hardware, no relay, no software; UNVERIFIED on this board). Fallback: battery-feed relay |
| XT60 pairs | not used for the drive | 6 pairs (motor leads) |
| Ultrasonic sensors | not in the old design | 5 sensors, pins 32 to 41, 5 V from the Mega 5V pin (**ASSUMED** model) |
| BNO085 power | 3.3 V board | Mega 3V3 pin, I2C through a level shifter |
| Pi supply | USB-PD port | own 4-cell battery shield on the Pi (owner, 2026-12-08) |
| Driver logic 5 V | ESP32 board | none needed: the driver makes its own 5 V. Left driver `5V` pin feeds the E-stop switch; `SLP` on the switched net `EN-ESTOP` |
| Signal wire | 24 to 26 AWG shielded ribbon | not documented |

## 10. USB plan

![Figure 13: USB topology](diagrams/13_usb_topology.svg)

*Figure 13. Only the Mega and the RPLiDAR must be on USB. The BNO085 and the MTF-02P are not USB devices: they reach the Pi inside Mega frames.*

* udev rules (`tools/99-igvc-rover.rules`) give `/dev/ttyMEGA` and `/dev/ttyRPLIDAR`. See [Raspberry Pi setup](SETUP_RASPBERRY_PI.md).
* Which physical Pi port each device uses is **ASSUMED**: the repo does not say.
* A USB webcam adds load on the Pi USB bus. `CLAUDE.md` recommends the CSI camera for that reason. The second (downward) webcam adds a second load; mount it about 0.40 m ahead of `base_link`, 0.30 m high, tilted 35 degrees down (ASSUMED, see the [bring-up guide](BRINGUP_GUIDE.md) section 4.4a).

## 11. Wiring checks before power

Use section 8 steps 2 to 4 and steps (a) and (b) of the [bring-up guide](BRINGUP_GUIDE.md#10-step-by-step-bring-up-procedure). In short: no short between bus and star ground, each driver `VCC` has its driver fuse and each motor lead its 10 A fuse, driver polarity checked, no Mega pin touches the 12.8 V bus, the orange `5V-DRV` and yellow `EN-ESTOP` wires do not touch the Mega 5V pin or each other (except through the switch), pin 30 reads LOW with the switch released and HIGH when pressed. Run `python3 tools/wiring/check_wiring.py` after any change to `netlist.py`.

## 12. Open items and not confirmed

Owner to fill in or confirm:
* Pi battery shield model and cell type (section 4.3). Does it supply 5.1 V at 5 A with the LiDAR, camera and Mega on USB?
* The 2 MD20Amp drivers (owner decision 2026-12-17: bought or not is not stated in the repo) and the 6 inline 10 A fuses (in hand, owner 2026-12-08). The 6 BTS7960 modules are spare.
* UNVERIFIED driver items: the board has an `SLP` pin and `SLP` low frees the motor; the header pin order; the DIP `S1`/`S2` current-limit values; control `GND` tied to power `GND`; the `5V` pin current; the `SLP` input level and input current. Exact MD20Amp page not found.
* Driver current: 22.5 A at max load against 20 A continuous (section 3.2). Driver fuse size (30 A RECOMMENDED), DIP setting, cooling: owner decides.
* Main fuse size (30 A first choice, OPEN). Motor stall and loaded current (measure).
* Measured `5V-DRV` level and current (section 3.3).
* Driver voltage range against 14.6 V (manual: 6 to 30 V; read the marking).
* TODO figures not regenerated by the 2026-12-17 change (hand-made SVG): Figure 2 (`02_power_tree.svg`), Figure 4 (`04_bts7960_channel.svg`), Figure 12 (`12_ground_star.svg`) and `protection_*` (`tools/docs/gen_protection_diagrams.py`). They still show 6 BTS7960 modules or the logic buck. Figures 1 and 11 had their labels edited (2 MD20Amp drivers, `PWM` / `DIR` pins); the Figure 11 pin boxes are otherwise unchanged. None of the figures was rendered and looked at: only XML validity was checked.
* Inline fuse type (slow-blow recommended), signal wire gauge, the motor-end plug make and the XT60 gender rule (section 5.3).
* Which physical wheel is front, middle, rear (mech team).
* E-stop (section 7): the rulebook wording (is a drive disable enough?), the `EN-ESTOP` reading with the switch open (below 0.8 V?), the `SLP` input current, the Q1 part, and the fallback power-cut relay.
* The BNO085 breakout type (power and I2C level), the MTF-02P pin order and TX level, the ultrasonic sensor model and pin order.
* The divider bottom leg on `GND` (section 6) and the driver control `GND` to power `GND` tie.

Not confirmed: no pin was measured on a board. The Mega firmware is not bench verified. The E-stop circuit, the 5 V and 3.3 V sources of the sensors, the level-shifter references, every colour except red/black, and the whole ultrasonic wiring are **ASSUMED** or **UNKNOWN**. `check_wiring.py` checks the netlist against `config.h` and against shorts. It does not prove that any wire was fitted correctly.

## 13. Netlist, checks and optimisation options

Files: `tools/wiring/netlist.py` (the design), `tools/wiring/gen_wiring.py` (writes Figures 7, 10, 14 and [WIRING_NETLIST.md](WIRING_NETLIST.md)), `tools/wiring/check_wiring.py` (pins against `config.h`, forbidden shorts, 2 drivers + 6 motor fuses + 6 XT60 motor pairs, current budgets).

```bash
python3 tools/wiring/check_wiring.py
python3 tools/wiring/gen_wiring.py
```

Options for the owner. NONE of them is decided or tested. Each one changes `netlist.py` first.

| ID | Option | Gain | Cost or risk | Verify first |
|---|---|---|---|---|
| O-1 | (OBSOLETE since 2026-12-17: the fan-out and the 6 module leads are gone) One control backbone perfboard near the Mega | | | |
| O-2 | XT30 instead of XT60 on the 6 motor leads (7.5 A max load) | Smaller and cheaper | The XT30 current rating was NOT checked and the motor stall current is UNKNOWN. XT60 is the safe default | XT30 data sheet, motor stall current |
| O-3 | (OBSOLETE since 2026-12-17) | | | |
| O-4 | One 4-ch BSS138 level shifter (the BOM lists 2) instead of two 2-ch shifters | One board instead of two: SDA, SCL, MTF TX and one spare channel | A 4-ch board shares one `HV` and one `LV` reference: fine here (5 V and 3.3 V). The INVENTORY already owns two 2-ch boards, so it saves wiring, not money | None |
| O-5 | Skip the MTF-02P shifter: 3.3 V TX straight into Mega RX1 | One channel fewer | The ATmega2560 high level threshold is about 0.6 x Vcc = 3.0 V (from memory, **UNVERIFIED**): 0.3 V margin. Scope the signal first | Data sheet value, scope |
| O-6 | Feed the ultrasonic block and the MTF-02P from a logic buck instead of the Mega 5V pin | (OBSOLETE since 2026-12-17: there is no logic buck) | | |
| O-7 | Ultrasonic leads: one 4-core cable per sensor with a JST-XH plug, or one shielded ribbon per side. Pins 32 to 41 are consecutive: TRIG, ECHO per sensor (32 TRIG, 33 ECHO, 34 TRIG, ...); this is the pin map of the Pi-tested `config.h` (2026-12-15) | Plug-and-play sensors | Cable length (about 1 m) and motor noise: keep away from motor leads. Do NOT share one TRIG for several sensors without a firmware change (the sweep pings one sensor at a time) | Echo waveform on the scope |
| O-8 | Power-cut relay (section 7: the FALLBACK if the driver has no `SLP`) | A real power cut | Parts cost, one more failure point | Rulebook wording |
| O-9 | (OBSOLETE since 2026-12-17: one input per Mega pin) | | | |
| O-10 | Fuse block (BOM optional) in place of the 6 inline motor fuses | One place for all fuses | Money; the owner already has the inline fuses | None |
