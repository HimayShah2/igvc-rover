# BOM_FINAL: GUJCOST Robofest 6.0 IGVC rover (sizing maths first, then purchase list)

> **Superseded in part (2026-12-06).** `docs/INVENTORY_FINAL.md` (2026-12-03, from the 2026-12-01 quotation) wins where it differs: the motors are Rhino IG32 WITHOUT encoders (this file models an RMCS-5030, whose datasheet was never found), there are 4 BTS7960 modules on 2 PWM pairs (not 3), and the arm servos are RKI-1248 (not MG996R; the servo rail maths in section 6 used the MG996R). Section 0 below is the old ownership assumption.

Date 2026-11-27. Budget Rs 40,000 for items still to buy. Tags: **[A]** = assumption, **[U]** = unverified number, **[E]** = price estimate (no live price fetched unless a source is named).
Searches done: RMCS-5030 datasheet NOT found (analogues only); robu.in 4S 20 A BMS listed (price cut off), other Indian stores BMS Rs 130-495 (Quartz Components Rs 309 ex-GST).

## 0. Ownership assumption (read first) [A]
CLAUDE.md section 1 lists 6x RMCS-5030 and 3x BTS7960 under "Actual Physical Hardware Present". This BOM treats them as **owned**. If they are NOT owned: motors about Rs 3,500 each (6 = Rs 21,000 [E]) + 3 drivers about Rs 1,500 [E] = Rs 22,500, which breaks the budget (see section 9).
Owned (excluded): Pi 5 16 GB, RPLiDAR, BNO085, Arduino Mega 2560, 1 camera. Frame, wheels, bogie links, shafts, couplers are mech-team items, NOT in this BOM [A].

## 1. Mass budget
| Item | kg |
|---|---|
| URDF total (chassis 8.0 + 6 wheels x 0.9 + sensors/arm links) | 14.7 (archive/2026-12-06/docs/SPEC_CONFLICTS.md; xacro chassis 8.0, wheel 0.9) |
| Real 6 motors+wheels 5.4 [A], frame/bogie 8 [A], 4S LiFePO4 12 Ah 1.6 [E], arm 2.0 [A], electronics+enclosure 1.5 [A], tread+wiring 1.0 [A] | about 19.5 |
| +10 % margin, small payload placeholder | **design mass m = 25 kg [A]** (matches the 25 kg dry budget in archive/2026-12-06/docs/SPEC_CONFLICTS.md) |
Check: 14.7 < 25 pass. URDF is under the real mass; update URDF mass after weighing. All maths below use 25 kg (15 kg shown for comparison).

## 2. Ramp torque (r = 0.10 m, 6 motors, rated 40 kgf.cm = 3.923 N.m each)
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
v0 = (60/60) x 2 pi x 0.10 = **0.628 m/s at 12 V** (matches config.h V_FULL_DUTY_M_S).
Model: v = v0 (V/12) (1 - T/T_stall), T_stall = 120 kgf.cm [U, from archive/2026-12-06/docs/hardware_procurement_guide.md ">120"]. Pack loaded V = 13.0 - 0.04 I_pack [A] (LiFePO4 curve, 12 Ah pack resistance 40 mohm [E]).
| Case | V loaded | v no load | torque fraction | v |
|---|---|---|---|---|
| Flat (typ 9 A) | 12.6 | 0.662 | 5 % (rolling) | **0.63 m/s** |
| 30 deg (14 A) | 12.45 | 0.652 | 17 % | 0.54 |
| 50 deg (22 A) | 12.2 | 0.639 | 27 % | 0.47 |
| Flat on 12.0 V (e.g. sagged 3S LiPo 11.1 V -> 0.58 no load) | 11.1 | 0.58 | 5 % | 0.55 FAIL |
0.6 m/s planner cap: reachable on flat with 4S LiFePO4 (0.63, margin 5 % only); NOT reachable on slopes (planner/speed estimate must expect 0.47-0.54) and not with a 3S LiPo. Skid-steer turning scrub lowers it further [U]. Consider cap 0.55.

## 4. Current budget (per motor)
RMCS-5030 datasheet not found. Model: I = I0 + T/(ke eta), ke = 12 V / 6.283 rad/s = 1.91 V.s/rad, I0 = 0.5 A (analogue 12 V 60 rpm planetary: 0.53 A, ServoCity), eta = 0.6 [A, U].
| State | T per motor | I per motor | 6 motors |
|---|---|---|---|
| Flat typical (incl. scrub) | - | 1.5 A [A] | 9 A |
| 30 deg | 2.04 N.m | 2.3 A | 13.8 A |
| 50 deg | 3.13 N.m | 3.2 A | 19.2 A |
| Rated 40 kgf.cm | 3.92 N.m | 3.9 A | 23.4 A |
| Stall (T 120 kgf.cm = 11.77 N.m) | - | 0.5 + 11.77/1.146 = 10.8, design **12 A** [U] (analogue datasheet 20 A) | 72 A |
BTS7960 driver: chip peak limit about 43 A; continuous without forced cooling about 15 A per module [E, U]. config.h drives only 2 PWM channels (left pins 5/2, right 6/7), so **3 motors in parallel per module**: 50 deg = 9.6 A, rated 11.7 A < 15 A PASS; stall 36 A < 43 A PASS (short). Third module = spare (pins would need changing to use it).
System at 50 deg: 19.2 + Pi 2.4 + misc 0.5 = **22 A** (rated everywhere: 26 A).
| Protection | Spec | Check |
|---|---|---|
| Main fuse | **30 A** blade, slow acceptable | 22 A x 1.36 = OK, 26 A OK; stall 72 A trips it (intended) |
| BMS | 40 A continuous | trips on dual-side stall (intended) |
| Branch fuses | 15 A per driver; 10 A servo buck input; 7.5 A Pi buck input | driver 11.7 A rated OK; Pi buck in 2.4 A; servo 6.6 A |
| Wire | 12 AWG battery-to-bus (30 A); 14 AWG to drivers and to motors (15 A); 16 AWG servo-buck input; 18 AWG Pi side; 14 AWG servo output | |

## 5. Battery
| Option | Result |
|---|---|
| 3S LiPo 11.1 V | 12.6 V full to 10 V; sags under 22 A; v about 0.55 (FAIL above); fire risk; REJECT (bench only) |
| **4S LiFePO4 12.8 V (chosen)** | flat 12.2-13.2 V, 14.6 V charge, 10 V cutoff; safe chemistry; v0 0.66 |
Energy: 3-min max-load run = 280 W x 3/60 = 14 Wh; 15-min mission at 200 W average [A: 10 min flat 140 W, 3 min ramp 280 W, 2 min arm 165 W] = 50 Wh. Total 64 Wh x 1.3 margin = 83 Wh; / 0.8 depth of discharge = 104 Wh; / 12.8 V = **8.1 Ah minimum**.
**Choice: 4S LiFePO4 12.8 V 12 Ah (154 Wh), BMS 40 A continuous.** Margin 1.48x; runtime 154 x 0.8 / 200 = 37 min. (Existing docs say 20 Ah / 50 A BMS: not needed, costs about 1 kg and about Rs 4,000 more [E].)
C-rate: continuous 22-26 A / 12 Ah = 2.2 C; require **>= 3 C continuous (36 A)** and BMS cutoff 40 A; stall 72 A = 6 C is blocked by BMS/fuse. Charger 14.6 V CC/CV 5 A (0.4 C, about 2.6 h).
**Battery divider:** V_max 14.6 V. Ratio 4.0 (30 k top / 10 k bottom, 1 % resistors): pin max 3.65 V (< 5 V ADC ref), 10 V cutoff = 2.5 V, 1 LSB = 5/1024 x 4 = **19.5 mV**, source impedance 7.5 kohm (< 10 kohm ADC advice) PASS. Add 100 nF at the pin. **Keep placeholder 4.0**; tolerance error up to about 2 %: calibrate with a multimeter after wiring [U]. (3S pack would have allowed 3.0.)

## 6. Power rails
| Rail | Load | Maths | Buck spec |
|---|---|---|---|
| Traction | 6 motors via 2 BTS7960 channels | section 4 | direct from battery, 30 A fuse |
| Pi 5 | 27 W (5.1 V x 5 A) | input = 25.5 W / 0.9 / 12.8 V = 2.2 A (2.4 A at 12 V) | **5.1 V 10 A buck** (a 5 A XL4015 is at its limit, no margin). Feed via 5 V GPIO/pogo; the Pi 5 will then limit USB to 600 mA unless `usb_max_current_enable=1` is set in config.txt [U, confirm against Raspberry Pi docs]. LiDAR + Mega + camera run from the Pi USB |
| Servo (deferred, MG996R) | 5 x 2.5 A stall = **12.5 A worst case** at 6 V [U, MG996R datasheet value] | realistic: 4 moving x 1 A + gripper stall 2.5 = 6.5 A; 12.5 A input = 75 W / 0.88 / 12.8 = 6.7 A | **6.0 V 10 A buck + 2200 uF**; stagger servo moves in firmware so < 10 A; 10 A input fuse |
| Mega | about 100 mA | from Pi USB | none |

## 7. BOM table
Unit price Rs, [E] unless a source is named.
### 7.1 Power
| Item | Qty | Spec | Why / maths | Rs | Own/Buy |
|---|---|---|---|---|---|
| Battery pack | 1 | 4S LiFePO4 12.8 V 12 Ah, BMS 40 A cont, XT60/XT90 lead | sec 5 | 6,500 | Buy |
| Charger | 1 | 14.6 V 5 A LiFePO4 CC/CV | 0.4 C | 1,100 | Buy |
| Main fuse + inline holder | 1 | 30 A blade, 12 AWG | sec 4 | 150 | Buy |
| 6-way fuse block | 1 | blade, LED | branch fuses | 400 | Buy |
| Blade fuse kit | 1 | 7.5/10/15/30 A | sec 4 | 150 | Buy |
| Master switch | 1 | 40 A+ rocker/key, 12 V | isolation | 350 | Buy |
| E-stop mushroom | 1 | 22 mm twist-release NC + box | Mega pin 30 + relay coil | 300 | Buy |
| E-stop relay + socket | 1 | 12 V automotive 40-80 A SPST | cuts drive rail only | 250 | Buy |
| Wire 12 AWG silicone | 4 m | red/black | battery bus 30 A | 500 | Buy |
| Wire 14 AWG silicone | 8 m | red/black | drivers, motors, servo out | 560 | Buy |
| Wire 16-18 AWG silicone | 6 m | | Pi, servo buck in | 300 | Buy |
| XT60 pairs | 6 | | branches | 360 | Buy |
| XT90-S anti-spark | 1 | | battery in | 150 | Buy |
| Ring terminals / ferrules kit | 1 | | | 250 | Buy |
| Bus bar / star-ground stud | 2 | 60 A | single ground point | 300 | Buy |
| Buck 5.1 V 10 A (Pi) | 1 | XL4016 or better | sec 6 | 450 | Buy |
| Rail caps + TVS | 3+3 | 2200 uF 25 V, SMBJ15A | motor transients | 180 | Buy |
| **Power subtotal** | | | | **12,250** | |
### 7.2 Drive electronics
| Item | Qty | Spec | Why | Rs | Own/Buy |
|---|---|---|---|---|---|
| RMCS-5030 motors | 6 | 12 V 60 rpm | | (21,000 if not owned) | Own [A] |
| BTS7960 modules | 3 | | 2 used, 1 spare | (1,500 if not owned) | Own [A] |
| BTS7960 spare | 1 | | field failure | 400 | Buy |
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
| Pi 5V power leads | 1 | | 100 |
| M2.5 standoffs | 1 set | | 80 |
| **Sensors/wiring subtotal** | | | **1,180** |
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
(E-stop button, relay, fuses, XT90-S, master switch are counted in Power.)

## 8. Deferred (priced separately, NOT in the 40,000)
| Item | Qty | Rs [E] |
|---|---|---|
| MG996R servo (model may change) | 5 | 3,000 |
| 6.0 V 10 A buck + caps (follows servo choice) | 1 | 700 |
| Second camera (Pi Camera 3 Wide) | 1 | 3,500 |
| Pi 5 active cooler / fan | 1 | 600 |
| Payload | - | unknown |
| **Deferred subtotal (excl. payload)** | | **7,800** |

## 9. Totals
| Group | Rs |
|---|---|
| Power | 12,250 |
| Drive electronics | 1,000 |
| Sensors/wiring | 1,180 |
| Chassis consumables | 3,350 |
| Safety | 2,000 |
| **Total to buy** | **19,780** |
| Budget | 40,000 |
| **Remaining** | **20,220** |
| Remaining after deferred 7,800 | 12,420 (before payload; 15 % price risk on 19,780 = 2,967 [A]) |
If motors/drivers are not owned: +22,500 -> total 42,280 exceeds 40,000 by 2,280 before deferred items.

## 10. Top 5 risks
1. **50 deg ramp**: needs mu >= 1.19 (slip at 42 deg with mu 0.9); tread unverified; 40 deg is feasible. Test the real tread on the real ramp surface.
2. **RMCS-5030 current/stall numbers are analogue-based [U]**: measure no-load and stall current on the bench before final fuse/BMS purchase; stall (72 A) trips fuse and BMS by design, so firmware needs current limit/soft start.
3. **Mass 25 kg is assumed**: weigh the fabricated rover; torque margin drops to 1.0 at 31 kg (50 deg) and the URDF mass (14.7 kg) must be updated.
4. **Ownership assumption for motors/BTS7960** and 3 motors per driver channel (only 2 PWM channels in config.h, 15 A continuous per module not verified).
5. **Power integrity**: Pi 5 5 V 5 A path (PD vs GPIO, `usb_max_current_enable` [U]), brownouts when motors start, 0.6 m/s only 5 % reachable on flat, I2C level on the BNO085 breakout [U], Mega firmware not bench-verified, rulebook E-stop/beacon rules [U].

## 11. Buy first (this week, mech team unblocked)
1. Rubber/silicone wheel tread samples + fastener kit + thread locker + enclosure (Rs about 2,400).
2. Battery pack + charger + XT90-S + 30 A fuse/holder + master switch (Rs about 8,250); the pack is the long lead and sets the mass and mounting.
3. 12/14/16-18 AWG wire, XT60s, ring terminals, bus bar (Rs about 2,400).
4. E-stop button + relay + wireless E-stop + beacon (Rs about 1,500).
5. Bench: motor no-load/stall current measurement, then 5.1 V Pi buck, level shifters, shield (Rs about 1,050).
