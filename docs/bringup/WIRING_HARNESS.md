# Wiring and Harness Guide

GUJCOST Robofest 6.0 rover. Raspberry Pi 5 + one Arduino Mega 2560 + 6 BTS7960 modules (one module per motor). This guide holds the wiring schematic, the Mega pin-out, the harness labels and wire tables, the ground plan, the USB plan and the team build procedure. A one-page workbench copy is in [WIRING_CARD.md](WIRING_CARD.md).

**Status.** Nothing here was wired or measured. Every pin comes from `firmware/mega_controller/include/config.h` (marked PROPOSED, not bench verified). Every value that no repo file confirms is marked **ASSUMED**. A value that is not in the repo and cannot be worked out is marked **UNKNOWN**: measure it or ask the owner. No pin was changed by the 2026-12-08 decision: the firmware is the same.

**Owner decisions of 2026-12-08 (used in this file).**
* ONE BTS7960 module per motor: 6 modules for 6 motors. The owner has the 6 modules and 6 fuses of 10 A with inline holders (one per module). Nothing to buy for the drivers.
* The Raspberry Pi 5 is powered by its own battery shield / HAT with 4 cells (a UPS-style board on the Pi). The shield model and the cell type are not stated: fill them in (section 4.3). The Pi is a self-powered island. Its only link to the rover is USB.
* The LiFePO4 pack (4S2P IFR32650, 12.8 V nominal, 12.8 to 14.6 V, 12 Ah, 3C) is the MAIN MOTOR battery. It powers the motors and the rest of the rover, not the Pi.

**Which source wins.** The firmware config wins over the old ESP32-era wiring guide (archived: `archive/2026-12-06/docs/wiring_guide.md`). Do not wire from the archived guide. Section 9 lists every difference.

Related: [guide index](README.md), [bring-up guide](BRINGUP_GUIDE.md) (power-on tests), [firmware setup](SETUP_FIRMWARE.md), [wiring card](WIRING_CARD.md).

## 1. Full wiring schematic

![Figure 10: full wiring schematic](diagrams/10_full_wiring_schematic.svg)

*Figure 10. Wires with the same net name are connected (`L_RPWM`, `L_LPWM`, `R_RPWM`, `R_LPWM`, `5V-LOG`, `GND`). Dashed boxes are ASSUMED wiring, parts not bought, or parts that are off in the PoC.*

How to read it:
* Thick line = battery or buck power. Thin line = signal. Grey line = USB.
* The arm servos and their rail are drawn, but the PoC runs without the arm (owner decision, `arm_enabled` false). Leave the servo buck unconnected for the PoC.
* The E-stop relay cuts only the drive rail. The Pi, the Mega and the sensors stay powered. The relay wiring is **ASSUMED**: see section 7.

Power tree and one-side wiring:

![Figure 2: power tree](diagrams/02_power_tree.svg)

*Figure 2. Power tree. The motor battery is on the left. The Pi island is at the bottom.*

![Figure 4: one side, Mega to 3 modules](diagrams/04_bts7960_channel.svg)

*Figure 4. Left side. The right side is the same with pins 6 and 7 and lead H-R.*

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
| 5V | | Mega 5 V pin | | Feeds the BNO085 and the MTF-02P (**ASSUMED**). It does NOT feed the 6 BTS7960 modules (section 3.3: separate logic buck, recommended) |
| GND | | Mega GND | | Joins the 6 BTS7960 logic `GND` pins through leads H-L and H-R |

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

R_EN, L_EN and VCC of each module need 5 V. The repo says: tie `R_EN` and `L_EN` high (to 5 V). It names no 5 V source (**ASSUMED** earlier: the Mega 5 V pin).
* Logic current of one module: **UNKNOWN** (not in the repo). Other loads on the Mega 5 V: Mega itself about 100 mA (BOM), MTF-02P 40 mA (INVENTORY), BNO085 and the 5 ultrasonic sensors in `config.h`: current not in the repo.
* The Mega is powered from the Pi USB, which comes from the Pi battery shield. Six module VCC lines on that path would load the Pi supply. A short on one module would pull the Pi down.
* **Recommendation (not a repo decision):** a small separate 5 V logic buck from the motor battery feeds the net `5V-LOG` (VCC, R_EN and L_EN of all 6 modules). The Pi no longer needs a buck (section 4.3), so buck 1 of the two "12 A 300 W" bucks in `INVENTORY_FINAL.md` is free: reuse it. Set the output to 5.0 V (**ASSUMED** value) with a multimeter BEFORE you connect any module. Put a small fuse in its input (2 A, **ASSUMED**: size it after you measure the logic current). Take its input from the main bus after the master switch, NOT through the E-stop relay. Join its minus to the star ground stud.
* The Mega 5 V pin is not connected to any module. Never join `5V-LOG` to the Mega 5 V pin: two 5 V sources in parallel.
* Measure the logic current with all 6 modules connected and write it on the wiring card.

### 3.4 Pin table of one BTS7960 module

The module has a signal header and two screw-terminal pairs. Pin order on the header differs between makers: read the silk screen on your module.

| Module pin | Wire | Goes to | Notes |
|---|---|---|---|
| `RPWM` | green, lead H-L or H-R | Mega pin 5 (left) or 6 (right) | 20 kHz |
| `LPWM` | blue, lead H-L or H-R | Mega pin 2 (left) or 7 (right) | 20 kHz |
| `R_EN` | orange | net `5V-LOG` | tied high, same wire as `VCC` |
| `L_EN` | orange | net `5V-LOG` | tied high |
| `R_IS`, `L_IS` | none | open | not read by the firmware (**ASSUMED** safe) |
| `VCC` | orange | net `5V-LOG` | one orange wire feeds `VCC`, `R_EN`, `L_EN` |
| `GND` | black, lead H-L or H-R | Mega GND | logic ground |
| `B+` | red, lead P-xx | drive rail, through the 10 A fuse | 14 AWG |
| `B-` | black, lead P-xx | star ground stud | 14 AWG, short |
| `M+` | red, lead M-xx | motor red wire | swap with `M-` if the wheel runs backwards |
| `M-` | black, lead M-xx | motor black wire | twisted with `M+`, 0.1 uF across the motor |

## 4. Power

### 4.1 Motor side: fuse chain

Motor battery (+) -> XT90-S -> main fuse -> master switch -> main bus -> E-stop relay contacts -> drive rail -> one 10 A inline fuse per module -> `B+`. Each `B-` returns to the star ground stud. Battery minus goes to the same stud.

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
| Logic buck 5 V (section 3.3) | 2 A (**ASSUMED**) | recommended |
| Servo buck | 10 A (BOM) | arm is OFF in the PoC: leave it open |
| Battery divider tap (A1) | none (30 k top resistor) | Figure 3 |

The BOM 6-way fuse block is no longer needed for the drive modules: the owner fuses are inline. Use the block (if bought) for the logic buck and servo buck, or skip it. Fuse type of the inline holders (blade or glass) is not stated: **UNKNOWN**.

### 4.2 Rail terminals

* Star ground stud or 60 A bus bar: battery minus, 6 x `B-`, logic buck minus, servo buck minus, relay coil return = 10 ring terminals. Check the bar has enough positions (**ASSUMED**: the BOM lists 2 bars).
* Drive rail bar: relay output plus 6 fused leads. Use the second BOM bus bar (**ASSUMED**).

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
* The E-stop relay cannot cut the Pi: it has no connection to the drive rail.
* The shield's own switch and charging are the Pi team's items.

## 5. Harness: labels, connectors, colours, wires

Print each ID on heat-shrink labels at BOTH ends of every lead. The colour code is **ASSUMED** (the repo documents only red and black for 12 and 14 AWG silicone): use it, and write it on the card.

| Signal | Colour |
|---|---|
| `RPWM` | green |
| `LPWM` | blue |
| `5V-LOG` | orange |
| signal / logic GND | black (thin) |
| power plus, `M+` | red (14 AWG) |
| power minus, `M-` | black (14 AWG) |

Connectors: only the types in `BOM_FINAL.md` section 7 and `INVENTORY_FINAL.md` are used. A plug that is not in them is marked ND (not documented).

### 5.1 Signal harness (Mega to modules)

One lead per side with 4 wires. At the module end each lead splits to 3 modules (3 branches of 4 wires). At the controller end the 4th wire (orange) does NOT go to the Mega: it goes to the logic buck output.

| ID | Wires | From | To | Connector | Gauge |
|---|---|---|---|---|---|
| H-L | green, blue, black, orange | Mega pin 5, pin 2, GND (orange: logic buck 5 V) | modules L1, L2, L3 | Mega end: Dupont or the Mega screw-terminal shield. Splits: WAGO 221 (one in, three out = 4 conductors per split: check the WAGO variant). Module end: Dupont female on the module header | ND |
| H-R | green, blue, black, orange | Mega pin 6, pin 7, GND (orange: logic buck 5 V) | modules R1, R2, R3 | same | ND |

Count of splits: 4 nets x 2 sides = 8 WAGO. The BOM lists 10 WAGO 221. The logic buck output and the Mega GND need 2 more joints: buy more WAGO if short (**ASSUMED** count).

Branch wires on one module header (6 positions used): `RPWM` green, `LPWM` blue, `R_EN` orange, `L_EN` orange, `VCC` orange, `GND` black. The orange lead splits three ways at the header (one WAGO or a crimp).

### 5.2 Power leads (rail to module)

| ID | From | To | Wires | Connector | Gauge |
|---|---|---|---|---|---|
| P-L1, P-L2, P-L3 | drive rail bar (red, through the 10 A inline fuse), star ground stud (black) | modules L1 to L3, `B+` and `B-` | red + black twin | XT60 pair in the lead (6 bought, one per lead). Ring terminals at the bars, ferrules in the module screw terminals | 14 AWG |
| P-R1, P-R2, P-R3 | same | modules R1 to R3 | red + black twin | same | 14 AWG |

### 5.3 Motor leads (module to motor)

| ID | From | To | Wires | Connector | Gauge |
|---|---|---|---|---|---|
| M-L1, M-L2, M-L3 | module `M+`, `M-` | left front, middle, rear motor | red + black, twisted | ferrules at the module. Motor end: ND | 14 AWG |
| M-R1, M-R2, M-R3 | module `M+`, `M-` | right front, middle, rear motor | red + black, twisted | same | 14 AWG |

Put 0.1 uF across each motor at the motor end. Keep signal wires 5 cm from motor leads.

### 5.4 Other power cables

| ID | From | To | Signal | Gauge | Connector | Colour |
|---|---|---|---|---|---|---|
| P1 | Battery + | Main fuse (via XT90-S) | +12.8 V | 12 AWG | XT90-S anti-spark | red |
| P2 | Main fuse | Master switch, then main bus | +12.8 V | 12 AWG | ring terminals or ferrules | red |
| P3 | Battery - | Star ground stud | 0 V | 12 AWG | ring terminal | black |
| P4 | Main bus | E-stop relay contacts, then drive rail bar | +12.8 V | 12 AWG (**ASSUMED**) | XT60 pair or terminals (ND) | red |
| P8 | Main bus | 2 A fuse, then logic buck input (recommended) | +12.8 V | 16 AWG (**ASSUMED**) | WAGO or XT60 (ND) | red |
| P9 | Logic buck output | WAGO node `5V-LOG` (orange wires of H-L and H-R) | +5 V | ND | WAGO | orange |
| P10 | Main bus | Fuse 10 A, then servo buck input (arm off) | +12.8 V | 16 AWG | XT60 pair (**ASSUMED**) | red |
| P11 | Servo buck output (+2200 uF) | Servos (5) | +6.0 to 7.4 V | 14 AWG | ND | red / black (**ASSUMED**) |
| P12 | Bus | Divider top resistor R1 (30 k) | +12.8 V sense | ND | ND | ASSUMED |
| P13 | E-stop switch (second contact block) | Relay coil, return to star stud | 12 V coil | ND | ND | **ASSUMED** (section 7) |

The Pi has no cable here: its supply is the shield (section 4.3). The old cables P8 (Pi buck input) and P9 (Pi buck output) of the 4-module design are removed.

### 5.5 Other signal cables

| ID | From | To | Signal | Gauge | Connector | Colour |
|---|---|---|---|---|---|---|
| S7 | Mega pin 30 | E-stop NC switch, then Mega GND | E-stop loop | ND | screw terminal | ASSUMED |
| S8 | Mega pins 20, 21 | BNO085 SDA, SCL | I2C 100 kHz | ND | JST-SH 1 mm 4-pin lead (Qwiic) | ASSUMED |
| S9 | Mega 5V, GND | BNO085 VIN, GND | power | ND | same lead | ASSUMED (breakout power pin) |
| S10 | MTF-02P TX | Level shifter LV side, then Mega pin 19 | UART 115200 | ND | JST-SH SH1.0-4P lead | ASSUMED (pin order: read the sensor label) |
| S11 | 5 V source | MTF-02P 5 V, GND | power 40 mA | ND | same lead | **ASSUMED** source (Mega 5V pin) |
| S12 | Divider mid-point | Mega A1 | 0 to 3.65 V | ND | solder or terminal | ASSUMED |
| S13 | Grip current sensor | Mega A0 | analog | ND | ND | not bought, arm off |
| S14 | Mega pins 22, 23, 24, 26 | Servo signal wires | 50 Hz servo | ND | servo 3-pin header | servo colours (ND) |

The 5 ultrasonic sensors (pins 32 to 41 in `config.h`) are not in this table: their wiring and supply are not documented in the repo (**UNKNOWN**).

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
* The divider bottom leg goes to star ground in Figure 3. A return to the Mega GND pin is an alternative: **ASSUMED**, not decided. Pick one and write it on the harness.
* Noise rules (from the archived ESP32-era guide, section 4; they still hold): 0.1 uF across each motor, twisted motor leads, signal and I2C wires 5 cm from motor leads.

## 7. E-stop wiring (open item)

* Signal loop: Mega pin 30, NC mushroom switch, GND (firmware). Healthy = closed.
* Drive-rail relay (BOM): one SPST automotive relay, 40 to 80 A, in the +12.8 V feed of the drive rail. INVENTORY lists two SRA-12VDC-CL 20 A relays instead (per side). Which one is used is **ASSUMED**: not decided.
* One switch contact cannot do both jobs (Figure 7). Use a 2-pole switch block, or a relay with a 5 V signal side. INVENTORY lists a 16 mm latching 3-pin switch that is rated as a signal switch only.
* Old guide: the E-stop sat inline on the main feed and cut everything, including the Pi. The Pi has its own battery shield and is not on the rover bus, so the E-stop cannot cut it. The relay cuts the drive rail only.

## 8. Team build procedure (power OFF until step 5)

Needs: the printed [wiring card](WIRING_CARD.md), a multimeter, the 6 modules, the 6 fuses and holders, the labels. Two people. The robot has its wheels OFF the ground for steps 5 to 11 (put it on a stand). Fuses are OUT until the step says to insert them. Stop at the first fail.

1. **Labels and layout.** Label all leads H-L, H-R, P-L1 to P-R3, M-L1 to M-R3 at both ends. Mount the 6 modules and write L1 to R3 on each. Fit the star ground stud and the drive rail bar. Check the module marking: the voltage range must cover 14.6 V.
2. **Power leads and rails (battery disconnected, main fuse out).** Build P-L1 to P-R3: red through the 10 A inline holder (fuse OUT) to the drive rail bar, black to the star stud. Fit the XT60 pairs. Build P1 to P4. Check: ring terminals tight, no bare copper.
3. **Motor and signal leads.** Build M-L1 to M-R3 (twisted, 0.1 uF at the motor). Build H-L and H-R with the WAGO splits and the Dupont ends. Connect the logic buck (not yet to the modules). Check: the orange wire does NOT reach the Mega 5V pin.
4. **Continuity checks (power OFF, all fuses out). Write each result on the card.**
   * Battery + to star stud: open (no short). Drive rail bar to star stud: open.
   * Each P lead: the red wire at the fuse holder reads to the module `B+` pin; the black wire reads to the star stud and to the module `B-`. `B+` to `B-` of each module: open.
   * Each H lead: green reaches `RPWM` of the 3 modules of that side and the Mega pin (5 left, 6 right). Blue reaches `LPWM` and pin 2 (left) or 7 (right). Black reaches `GND` of the 3 modules and Mega GND. Green to blue to black: no short.
   * Orange: reaches `VCC`, `R_EN`, `L_EN` of all 6 modules and the logic buck output. Orange to Mega 5V pin: open. Orange to black: open.
   * Left lead to right lead: green-left to green-right open (different pins).
   * M leads: `M+` and `M-` of each module reach the right motor and are not shorted to each other or to `B-`.
   * Mega pin 30 to GND: closed with the E-stop released, open when pressed.
5. **Logic power, no motor power.** Do NOT insert the 10 A fuses. Insert the main fuse, close the master switch (or connect the logic buck input only). Measure the logic buck output: 5.0 V (**ASSUMED**) before you connect the orange wire to the modules. Then connect it and measure the current. Write it on the card.
6. **Mega and link.** Power the Pi from its shield. Connect USB U1. Flash and check the link (bring-up guide step (c)). Measure the PWM at the module header (section 3.2 bench check).
7. **Rail check.** Switch the master switch on, E-stop released. Measure the drive rail 12.2 to 13.2 V (LiFePO4). Switch off.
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

   If ONE wheel runs backwards: switch off, swap `M+` and `M-` of THAT module only. If a whole side runs backwards: swap `M+` and `M-` on its 3 modules. **Never swap the PWM pins or the RPWM and LPWM wires**: the firmware, the planner and the module logic expect `RPWM` on the forward pin. Mirrored motors on the two sides are normal: they often need opposite `M+` and `M-`.
   If one wheel does not turn: check its fuse, `5V-LOG` at its header, `RPWM` and `LPWM` at its header, `B+` and `B-`. Touch the modules after 2 minutes: stop if too hot.
10. **E-stop test** (bring-up guide step (d)): command a slow forward move, press the E-stop: all wheels stop at once and `estop` is `true`. Release: it stays latched. Clear with `true` then `false` on `/estop`. Test the 500 ms watchdog: Ctrl-C the publisher, the wheels stop within 0.5 s. Check that the Pi and the Mega stay on when the E-stop is pressed.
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
| E-stop pin | GPIO 34, active low | pin 30, NC to GND, HIGH = E-stop |
| IMU I2C | GPIO 21 / 22, 3.3 V | pins 20 / 21, 5 V logic (level shifter if not tolerant) |
| Motors | 6x RMCS-5030, 4 A each | 6x Rhino IG32 (7.5 A max load each, stall not stated) |
| BTS7960 modules | 3 (dual) | 6 modules, one per motor, 2 PWM pairs (3 modules per pair) |
| Servos | 5x MG996R on 6.0 V | 5x RKI-1248 on 6.0 to 7.4 V, arm off in the PoC |
| Battery | 12.8 V 20 Ah | 12.8 V 12 Ah |
| Main fuse | 40 A | 30 A (BOM first choice; size OPEN: section 4.1) |
| Module fuse | 15 A per driver | 10 A per module (owner) |
| Servo buck fuse | 5 A | 10 A (BOM) |
| E-stop position | inline on the main feed, cuts everything | cuts the drive rail only (relay) |
| Pi supply | USB-PD port | own 4-cell battery shield on the Pi (owner, 2026-12-08) |
| Module logic 5 V | ESP32 board | separate logic buck (recommended), not the Mega pin |
| Signal wire | 24 to 26 AWG shielded ribbon | not documented |

## 10. USB plan

![Figure 13: USB topology](diagrams/13_usb_topology.svg)

*Figure 13. Only the Mega and the RPLiDAR must be on USB. The BNO085 and the MTF-02P are not USB devices: they reach the Pi inside Mega frames.*

* udev rules (`tools/99-igvc-rover.rules`) give `/dev/ttyMEGA` and `/dev/ttyRPLIDAR`. See [Raspberry Pi setup](SETUP_RASPBERRY_PI.md).
* Which physical Pi port each device uses is **ASSUMED**: the repo does not say.
* A USB webcam adds load on the Pi USB bus. `CLAUDE.md` recommends the CSI camera for that reason. The second (downward) webcam adds a second load; mount it about 0.40 m ahead of `base_link`, 0.30 m high, tilted 35 degrees down (ASSUMED, see the [bring-up guide](BRINGUP_GUIDE.md) section 4.4a).

## 11. Wiring checks before power

Use section 8 steps 2 to 4 and steps (a) and (b) of the [bring-up guide](BRINGUP_GUIDE.md#10-step-by-step-bring-up-procedure). In short: no short between bus and star ground, each module `B+` has its 10 A fuse, no Mega pin touches the 12.8 V bus, the orange `5V-LOG` wire does not touch the Mega 5V pin, pin 30 closes to GND with the switch released.

## 12. Open items and not confirmed

Owner to fill in or confirm:
* Pi battery shield model and cell type (section 4.3). Does it supply 5.1 V at 5 A with the LiDAR, camera and Mega on USB?
* The 6 BTS7960 modules and 6 inline 10 A fuses are in hand (owner confirmed 2026-12-08; the quotation listed 4 modules).
* Main fuse size (30 A first choice, OPEN). Motor stall and loaded current (measure).
* Logic 5 V: use buck 1 (reused from the Pi) set to 5.0 V, 2 A input fuse: both ASSUMED. Measured logic current.
* Fan-out bench result for 3 modules on one Mega pin (section 3.2).
* Module logic GND tied to `B-` on the board (meter).
* Module voltage range against 14.6 V (marking).
* Inline fuse type, XT60 count for the extra branches, WAGO count, signal wire gauge, motor-end connector.
* Which physical wheel is front, middle, rear (mech team).
* The E-stop relay wiring (section 7).

Not confirmed: no pin was measured on a board. The Mega firmware is not bench verified. The 5 V source of the BNO085 and the MTF-02P, the level-shifter reference, every colour except red/black, and the wiring of the 5 ultrasonic sensors are **ASSUMED** or **UNKNOWN**.
