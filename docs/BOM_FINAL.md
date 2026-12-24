# BOM_FINAL: GUJCOST Robofest 6.0 IGVC rover (sizing maths first, then purchase list)

> **Updated 2026-12-06 for the real parts.** Sections 2 to 6 were first written for the RMCS-5030 (datasheet never found, encoder motor) and MG996R servos. They are now redone for the motors and servos in `docs/INVENTORY_FINAL.md` (2026-12-01 quotation): Rhino IG32 WITHOUT encoder (60 RPM no-load, 40 kg.cm rated, 0.8 A no-load, 7.5 A max load, **stall current not stated**), 2 Rhino MD20Amp drivers (one per side, 3 motors each; owner decision 2026-12-17, replaces 6 BTS7960 modules of 2026-12-08), RKI-1248 servos (stall current not stated). Every current below is a model [E] built from those three listing numbers (see section 4), not a measurement. Where the two files disagree, `INVENTORY_FINAL.md` wins. Section 0 and the price tables (section 7 to 9) still carry the old ownership assumption: prices of the quotation are not in this repository.

Date 2026-11-27 (drive and Pi power lines updated 2026-12-08: 6 modules, Pi on its own battery shield; the Pi buck, its leads and its fuse are removed from the buy list, so the totals in section 9 fall by Rs 550). Budget Rs 40,000 for items still to buy. Tags: **[A]** = assumption, **[U]** = unverified number, **[E]** = price estimate (no live price fetched unless a source is named).
Searches done (for the first, RMCS-5030 version of this file): RMCS-5030 datasheet NOT found (analogues only); robu.in 4S 20 A BMS listed (price cut off), other Indian stores BMS Rs 130-495 (Quartz Components Rs 309 ex-GST).

## 0. Ownership assumption (read first) [A]
This section was written when CLAUDE.md listed 6x RMCS-5030 and 3x BTS7960 as owned. CLAUDE.md lists 6x Rhino IG32 and 4x BTS7960 (quotation of 2026-12-01; the owner decided on 2026-12-08 to use 6 BTS7960 modules, one per motor; on 2026-12-17 he replaced them by 2 Rhino MD20Amp drivers, one per side: the 6 BTS7960 are spare) (`docs/INVENTORY_FINAL.md`; the quotation prices are not in this repository). The old estimate for buying them (motors about Rs 3,500 each, 6 = Rs 21,000 [E], drivers about Rs 1,500 [E], Rs 22,500 in all) was a guess for a different motor and is kept only to show how the totals in section 9 were built: do not read it as the Rhino price.
Owned (excluded): Pi 5 16 GB, RPLiDAR, BNO085, Arduino Mega 2560, 1 camera. Frame, wheels, bogie links, shafts, couplers are mech-team items, NOT in this BOM [A].

## 1. Mass budget
| Item | kg |
|---|---|
| URDF total (chassis 8.0 + 6 wheels x 0.9 + sensors/arm links) | 14.7 (archive/2026-12-06/docs/SPEC_CONFLICTS.md; xacro chassis 8.0, wheel 0.9) |
| Real 6 motors+wheels 5.4 [A], frame/bogie 8 [A], 4S LiFePO4 12 Ah 1.6 [E], arm 2.0 [A], electronics+enclosure 1.5 [A], tread+wiring 1.0 [A] | about 19.5 |
| +10 % margin, small payload placeholder | **design mass m = 25 kg [A]** (matches the 25 kg dry budget in archive/2026-12-06/docs/SPEC_CONFLICTS.md) |
Check: 14.7 < 25 pass. URDF is under the real mass; update URDF mass after weighing. All maths below use 25 kg (15 kg shown for comparison).

## 2. Ramp torque (r = 0.10 m, 6 motors, rated 40 kgf.cm = 3.923 N.m each, the Rhino IG32 listing value)
Formula: T_total = m g sin(theta) r ; per motor = T_total/6 ; 1 kgf.cm = 0.09807 N.m. Rolling resistance and acceleration add about 10 % [A].
| Case | m g sin(theta) | T_total | per motor | kgf.cm | vs rated 40 | with +10 % |
|---|---|---|---|---|---|---|
| 50 deg, 25 kg | 245.25 x 0.766 = 187.9 N | 18.79 N.m | 3.13 N.m | **31.9** | margin 1.25x, PASS | 35.1 -> 1.14x, PASS |
| 30 deg, 25 kg | 122.6 N | 12.26 N.m | 2.04 N.m | 20.8 | 1.92x, PASS | 22.9 -> 1.75x |
| 50 deg, 15 kg | 112.7 N | 11.27 N.m | 1.88 N.m | 19.2 | 2.08x, PASS | - |
Max mass at rated torque, 50 deg: 6 x 3.923 / (0.1 x 9.81 x 0.766) = **31.3 kg** (30 deg: 48 kg). Motor torque is NOT the limit.

**Traction (mu = 0.9):** slip angle = atan(0.9) = **42.0 deg**. Need mu >= tan(50) = **1.19**. At 30 deg need 0.58 PASS; at 40 deg (rulebook text in archive/2026-12-06/docs/COMPETITION_COVERAGE.md) need 0.84 PASS (thin).
**50 deg is physically impossible on mu 0.9 surfaces** (wheels slip regardless of motor torque). It is possible only with mu >= 1.19 (soft rubber/silicone tread on a rough dry surface) [U]. Tread item added in chassis group. Tip-over: tan(theta_tip) = (0.754/2)/h_cg; h_cg 0.25 m [A] gives 56.5 deg, thin margin with arm raised; keep arm stowed (CG low) on ramps.

## 3. Speed (60 rpm no load, r = 0.10 m)
v0 = (60/60) x 2 pi x 0.09 = **0.565 m/s at 12 V** (no load, no firmware gain). config.h `V_FULL_DUTY_M_S` = 0.74 m/s includes `MOTOR_SPEED_GAIN` 1.31.
Model: v = v0 (V/12) (1 - T/T_stall). **The Rhino IG32 listing gives no stall torque and no speed under load [U].** T_stall = 120 kgf.cm is kept only as a PLACEHOLDER (it came from an analogue of the old RMCS-5030); the 30 and 50 deg rows are therefore guesses. Pack loaded V = 13.0 - 0.04 I_pack [A] (LiFePO4 curve, 12 Ah pack resistance 40 mohm [E]); I_pack = motors (section 4) + 2.9 A (Pi + misc).
| Case | I_pack | V loaded | v no load | torque fraction | v |
|---|---|---|---|---|---|
| Flat (typ 9 A motors) | 11.9 A | 12.5 | 0.655 | 5 % (rolling) | **0.62 m/s** |
| 30 deg | 28.6 A | 11.9 | 0.621 | 17 % | 0.52 |
| 50 deg | 39.8 A | 11.4 | 0.597 | 27 % | 0.44 |
| Flat on 12.0 V (e.g. sagged 3S LiPo 11.1 V -> 0.58 no load) | | 11.1 | 0.58 | 5 % | 0.55 FAIL |
0.6 m/s planner cap: reachable on flat with 4S LiFePO4 (0.62, margin about 3 % only [E]); NOT reachable on slopes (planner/speed estimate must expect about 0.44-0.52 [E, U]) and not with a 3S LiPo. Skid-steer turning scrub lowers it further [U]. Consider cap 0.55. Measure the real no-load and loaded speed on the bench.

## 4. Current budget (per motor)
Source numbers (`docs/INVENTORY_FINAL.md`, Robokits listing of the 60 RPM encoder version of the Rhino IG32): no-load 0.8 A, max load 7.5 A, stall not stated. Model [E, U]: I = 0.8 A + (7.5 - 0.8) A x T / 3.923 N.m, linear, assuming the listed "max load" is the rated 40 kg.cm. The listing does not say so.
| State | T per motor | I per motor | 6 motors |
|---|---|---|---|
| Flat typical (incl. scrub) | - | 1.5 A [A] | 9 A |
| 30 deg | 2.04 N.m | 4.3 A | 25.7 A |
| 40 deg (rulebook text) | 2.63 N.m | 5.3 A | 31.7 A |
| 50 deg | 3.13 N.m | 6.2 A | 36.9 A |
| Rated 40 kgf.cm (listing "max load") | 3.92 N.m | 7.5 A | 45 A |
| Stall | - | **not stated; do not size from a guess** | measure on the bench |
MD20Amp driver (2026-12-17; board page not found, figures from the Robokits RMCS-2313 manual and Cytron MD20A data sheet: UNVERIFIED for the board): 6 to 30 V, 20 A continuous, 60 A peak. config.h drives only 2 PWM channels (left pins 5/2, right 6/7), so every motor on a side gets the same duty. With 2 drivers (3 motors in parallel per driver): each driver carries 3 x 6.2 A = 18.6 A at 50 deg and 22.5 A at rated load, above its 20 A continuous rating. Stall current is unknown. The driver limiter chops the PWM at its DIP limit (60 / 40 / 16 A). Wiring: `docs/bringup/WIRING_HARNESS.md`.
System at 50 deg: 36.9 + misc 0.5 = **about 37 A** on the motor bus (the Pi is on its own battery shield since 2026-12-08; the earlier 2.4 A Pi share is gone). Everything at rated load: 6 x 7.5 = 45 A (+ misc about 0.5 A). The pack is 3C = 36 A: all six motors at max load exceed it, normal driving does not.
**This is above the 36 A (3C) battery rating and at the 40 A BMS limit, and above the 30 A main fuse of the old table.** A 30 A fuse and a 40 A BMS would trip on a long 50 deg climb (INVENTORY section 3 makes the same point for 45 A). Open decision: a larger fuse (for example 40 A) with a BMS of at least 50 A, or a lower ramp expectation, after the real motor current is measured.
| Protection | Spec | Check |
|---|---|---|
| Main fuse | **30 A** blade (this BOM's first choice; no fuse is in the quotation); OPEN: 40 A if the 50 deg climb is required | 40 A at 50 deg trips a 30 A fuse; 30 deg (28.6 A) is just under it |
| BMS | 40 A continuous (as listed) | 50 deg (about 40 A) is at the limit |
| Branch fuses | 30 A per MD20Amp driver (RECOMMENDED, owner decides); 10 A per motor lead (owner has 6 with inline holders; motor 7.5 A max load, stall not stated); 10 A servo buck input; no logic buck since 2026-12-17. The 7.5 A Pi buck fuse is gone: the Pi has its own battery shield | one motor per 10 A fuse: 7.5 A max load under the 10 A fuse. If it blows in normal driving, measure the motor current before you fit 15 A. Driver fuse 30 A: 22.5 A at max load for 3 motors |
| Wire | 12 AWG battery-to-bus; 14 AWG to drivers and to motors (15 A); 16 AWG servo-buck input; 18 AWG Pi side; 14 AWG servo output | |

## 5. Battery
| Option | Result |
|---|---|
| 3S LiPo 11.1 V | 12.6 V full to 10 V; sags under about 40 A; v about 0.55 (FAIL above); fire risk; REJECT (bench only) |
| **4S LiFePO4 12.8 V (chosen)** | flat 12.2-13.2 V, 14.6 V charge, 10 V cutoff; safe chemistry; v0 0.66 |
Energy [E]: 3-min 50 deg climb = about 465 W (36.9 A x 12.6 V) x 3/60 = 23 Wh; 15-min mission at about 200 W average [A: 10 min flat 140 W = 23 Wh, 3 min ramp 465 W = 23 Wh, 2 min arm 165 W = 5.5 Wh, total 52 Wh] = 52 Wh. Total 23 + 52 = 75 Wh x 1.3 margin = 98 Wh; / 0.8 depth of discharge = 122 Wh; / 12.8 V = **9.5 Ah minimum**.
**Choice: 4S LiFePO4 12.8 V 12 Ah (154 Wh), BMS 40 A continuous.** Margin 1.26x on energy; runtime 154 x 0.8 / 200 = 37 min. (Existing docs say 20 Ah / 50 A BMS: the energy is not the problem, the CURRENT is: see the C-rate line.)
C-rate: continuous 40-48 A / 12 Ah = 3.3-4.0 C at 50 deg and at rated load. The pack is listed 3C = 36 A continuous (INVENTORY section 1), so a long 50 deg climb is ABOVE the pack rating [E, U]; 30 deg (about 29 A, 2.4 C) is inside it. Charger 14.6 V CC/CV 5 A (0.4 C, about 2.6 h).
**Battery divider:** V_max 14.6 V. Ratio 4.0 (30 k top / 10 k bottom, 1 % resistors): pin max 3.65 V (< 5 V ADC ref), 10 V cutoff = 2.5 V, 1 LSB = 5/1024 x 4 = **19.5 mV**, source impedance 7.5 kohm (< 10 kohm ADC advice) PASS. Add 100 nF at the pin. **Keep placeholder 4.0**; tolerance error up to about 2 %: calibrate with a multimeter after wiring [U]. (3S pack would have allowed 3.0.)

## 6. Power rails
| Rail | Load | Maths | Buck spec |
|---|---|---|---|
| Traction | 6 motors via 2 MD20Amp drivers (one per side, 3 motors in parallel) | section 4 | direct from battery; fuse size OPEN (section 4) |
| Pi 5 | 27 W (5.1 V x 5 A) | **Owner decision 2026-12-08: not on the motor bus.** The Pi has its own 4-cell battery shield (model and cell type: owner fills in). The old maths (25.5 W / 0.9 / 12.8 V = 2.2 A at the bus) no longer loads the motor battery | No Pi buck. The shield must give 5.1 V at 5 A with the LiDAR, camera and Mega on USB (check the Raspberry Pi 5 power specification). From the 5 V pins the Pi 5 limits USB to 600 mA unless `usb_max_current_enable=1` is set in config.txt [U, confirm against Raspberry Pi docs]. The free 12 A buck is no longer needed as a logic buck (2026-12-17) |
| Driver logic 5 V | none: the MD20Amp makes its own 5 V on its header (`5V` pin, output). Only the E-stop circuit uses it (a few mA) | measure `5V-DRV` | No logic buck (2026-12-17). See `WIRING_HARNESS.md` section 3.3 |
| Servo (RKI-1248, arm off in the PoC) | **stall current not stated [U]**; similar 20 kg.cm servos draw about 2.5-3 A at stall [E], 5 stalled about 15 A; realistic peak 7-8 A [E] (shoulder + elbow holding, gripper stall, waist moving) | INVENTORY section 2 | **6.0 V buck + 2200 uF**; one cheap "12 A" buck (about 8 A real) has no margin: INVENTORY recommends a third buck so the servos split over two; start at 6.0 V, up to 7.4 V only if torque is short; 10 A input fuse |
| Mega | about 100 mA | from Pi USB | none |

## 7. BOM table
Unit price Rs, [E] unless a source is named.
### 7.1 Power
| Item | Qty | Spec | Why / maths | Rs | Own/Buy |
|---|---|---|---|---|---|
| Battery pack | 1 | 4S LiFePO4 12.8 V 12 Ah, BMS 40 A cont, XT60/XT90 lead | sec 5 | 6,500 | Buy |
| Charger | 1 | 14.6 V 5 A LiFePO4 CC/CV | 0.4 C | 1,100 | Buy |
| Main fuse + inline holder | 1 | 30 A blade, 12 AWG | sec 4 | 150 | Buy |
| 6-way fuse block | 1 | blade, LED | optional: the owner has 6 inline 10 A holders for the motor leads, so the block is only needed for the 2 driver fuses (30 A) and the servo buck fuse | 400 | Optional |
| Blade fuse kit | 1 | 7.5/10/15/30 A | sec 4 | 150 | Buy |
| Master switch | 1 | 40 A+ rocker/key, 12 V | isolation | 350 | Buy |
| E-stop mushroom | 1 | single-pole latching, COM + NC used (16 mm in INVENTORY; 22 mm + box priced here) | hardware drive disable: switch between the left driver `5V` pin (5V-DRV) and EN-ESTOP (`SLP` of both MD20Amp drivers; UNVERIFIED on the board); the Mega reads it through the NPN on pin 30 | 300 | Buy |
| E-stop power-cut relay + socket | 0 | OPTIONAL, 12 V automotive 40 A or more, in the BUS+ feed of the 6 branch fuses | only if the rulebook needs a real power cut (rulebook text UNVERIFIED); not in the default build, not drawn, not counted (was Rs 250) | 0 | Optional |
| Wire 12 AWG silicone | 4 m | red/black | battery bus 30 A | 500 | Buy |
| Wire 14 AWG silicone | 8 m | red/black | drivers, motors, servo out | 560 | Buy |
| Wire 16-18 AWG silicone | 6 m | | Pi, servo buck in | 300 | Buy |
| XT60 pairs | 14 | 6 for the drive (6 motor leads driver MA/MB to motor; the 6 power-lead pairs were dropped 2026-12-17) + 8 spare. Quantity and price NOT recomputed | Rs 60 per pair (360 / 6); source side female, load side male (ASSUMED) | 840 | Buy |
| E-stop NPN + 2 x 10 k resistors | 1 set | 2N2222 or BC547 class (ASSUMED part), R_PD + R_B | pin-30 inverter and pull-down; price ASSUMED | 20 | Buy |
| XT90-S anti-spark | 1 | | battery in | 150 | Buy |
| Ring terminals / ferrules kit | 1 | | | 250 | Buy |
| Bus bar / star-ground stud | 2 | 60 A | single ground point | 300 | Buy |
| Buck 5.1 V 10 A (Pi) | 0 | not needed: the Pi has its own battery shield (2026-12-08) | sec 6 | 0 | Not needed |
| Rail caps + TVS | 3+3 | 2200 uF 25 V, SMBJ15A | motor transients | 180 | Buy |
| **Power subtotal** | | | | **12,050** | |
### 7.2 Drive electronics
| Item | Qty | Spec | Why | Rs | Own/Buy |
|---|---|---|---|---|---|
| Rhino IG32 motors (no encoder) | 6 | 12 V 60 rpm 40 kg.cm | in the 2026-12-01 quotation (price not in this repo) | not counted | Bought |
| MD20Amp driver (Rhino, Robokits) | 2 | | one per side, 3 motors in parallel (owner decision 2026-12-17; price NOT in this repo: ADD to the totals) | not counted | Buy (UNVERIFIED) |
| BTS7960 modules | 6 | | SPARE since 2026-12-17 (were the drive 2026-12-08) | not counted | Owned |
| BTS7960 spare | 0 | | not needed: the 6 BTS7960 in hand are spare. The Rs 400 is still in the subtotal and totals below (NOT recomputed) | 400 | Not needed |
| Driver fuse 30 A + holder | 2 | RECOMMENDED, owner decides | one per MD20Amp driver; price NOT in this repo | not counted | Buy |
| Inline fuse 10 A + holder | 6 | one per motor lead (on the driver `MA` side) | owner has them | not counted | Owned |
| Mega screw-terminal shield | 1 | | wiring reliability | 450 | Buy |
| Divider 30 k + 10 k 1 %, 100 nF | 2 sets | | sec 5 | 30 | Buy |
| I2C level shifter 4-ch BSS138 | 2 | | BNO085 breakout 5 V tolerance UNVERIFIED | 120 | Buy |
| **Drive subtotal** | | | | **1,000** | |
### 7.3 Sensors / wiring
| Item | Qty | Why | Rs |
|---|---|---|---|
| USB A-B cable + ferrite (Mega) | 1 | /dev/ttyMEGA | 150 |
| Dupont kit | 1 | | 150 |
| WAGO 221 lever connectors | 10 | | 350 |
| Heat shrink, spiral wrap, ties | 1 set | | 350 |
| Pi 5V power leads | 0 | not needed (own battery shield) | 0 |
| M2.5 standoffs | 1 set | | 80 |
| **Sensors/wiring subtotal** | | | **1,080** |
(Own: RPLiDAR, BNO085, camera, Pi. If the Pi has no SD card: 64 GB A2 about Rs 600 [E], not counted.)
### 7.4 Chassis consumables
| Item | Qty | Why | Rs |
|---|---|---|---|
| M3/M4/M5 fastener + nyloc kit | 1 | | 700 |
| Thread locker | 1 | | 250 |
| ABS enclosure about 300x200x120 | 1 | | 700 |
| Foam/Velcro/vibration mounts | 1 | | 250 |
| Rubber/silicone wheel tread for 6 wheels | 1 | mu >= 1.19 for 50 deg (sec 2) [U] | 1,200 |
| Cable glands + grommets | 8 | | 250 |
| **Chassis subtotal** | | | **3,350** |
### 7.5 Safety
| Item | Why | Rs |
|---|---|---|
| Wireless E-stop (433 MHz relay remote) | rulebook requirement UNVERIFIED | 600 |
| 12 V red/amber beacon | rulebook UNVERIFIED | 350 |
| LiFePO4 fire bag | storage/charge | 600 |
| Panel V/A meter 100 A shunt | live current | 450 |
| **Safety subtotal** | | **2,000** |
(E-stop button, NPN + resistors, fuses, XT90-S, master switch are counted in Power.)

## 8. Deferred (priced separately, NOT in the 40,000)
| Item | Qty | Rs [E] |
|---|---|---|
| Arm servos (RKI-1248 per INVENTORY; the 3,000 below is the old MG996R estimate, price not re-checked) | 5 | 3,000 |
| 6.0 V 10 A buck + caps (follows servo choice) | 1 | 700 |
| Second camera (Pi Camera 3 Wide) | 1 | 3,500 |
| Pi 5 active cooler / fan | 1 | 600 |
| Payload | - | unknown |
| **Deferred subtotal (excl. payload)** | | **7,800** |

## 9. Totals
| Group | Rs |
|---|---|
| Power | 12,050 |
| Drive electronics | 1,000 |
| Sensors/wiring | 1,080 |
| Chassis consumables | 3,350 |
| Safety | 2,000 |
| **Total to buy** | **19,480** |
| Budget | 40,000 |
| **Remaining** | **20,520** |
| Remaining after deferred 7,800 | 12,720 (before payload; 15 % price risk on 19,480 = 2,922 [A]) |
**NOT recomputed after the 2026-12-17 driver change (TODO):** the 2 MD20Amp drivers and the 2 driver fuses are not priced here; the Rs 400 spare BTS7960 and 8 XT60 pairs (Rs 480) are still counted. If motors/drivers are not owned: +22,500 -> total 41,980 exceeds 40,000 by 1,980 before deferred items.

## 10. Top 5 risks
1. **50 deg ramp**: needs mu >= 1.19 (slip at 42 deg with mu 0.9); tread unverified; 40 deg is feasible. Test the real tread on the real ramp surface.
2. **Rhino IG32 currents are a model [E, U]**: only no-load 0.8 A and max load 7.5 A are listed, stall is not stated. Measure no-load, loaded and stall current on the bench before the final fuse/BMS purchase; the stall current is unknown, so firmware needs a current limit/soft start (the Mega has a duty slew limit only, no current sensing on the motors).
3. **Mass 25 kg is assumed**: weigh the fabricated rover; torque margin drops to 1.0 at 31 kg (50 deg) and the URDF mass (14.7 kg) must be updated.
4. **Driver current**: 2 MD20Amp drivers (one per side), each with 3 motors in parallel: 22.5 A at max load against 20 A continuous (UNVERIFIED board data; stall unknown; the limiter chops at its DIP setting). Cool the drivers and measure the real side current (`WIRING_HARNESS.md` section 3.2). The E-stop through `SLP` is UNVERIFIED (needs the pin; fallback: relay in the battery feed).
5. **Power integrity**: Pi 5 5 V 5 A path from its battery shield (`usb_max_current_enable` [U], shield model open), brownouts when motors start, 0.6 m/s only about 3 % below the flat top speed (section 3), I2C level on the BNO085 breakout [U], Mega firmware not bench-verified, rulebook E-stop/beacon rules [U].

## 11. Buy first (this week, mech team unblocked)
1. Rubber/silicone wheel tread samples + fastener kit + thread locker + enclosure (Rs about 2,400).
2. Battery pack + charger + XT90-S + main fuse/holder (30 A was the first choice; size OPEN, section 4) + master switch (Rs about 8,250, old estimate); the pack is the long lead and sets the mass and mounting.
3. 12/14/16-18 AWG wire, XT60s, ring terminals, bus bar (Rs about 2,750: wire 1,360 + XT60 840 + ring 250 + bus bar 300).
4. E-stop button + NPN/resistors + wireless E-stop + beacon (Rs about 1,270: 300 + 20 + 600 + 350).
5. Bench: motor no-load/stall current measurement, then level shifters, shield (Rs about 1,050).
