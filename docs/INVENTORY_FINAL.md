# Final inventory (2026-12-03) and power check

Sources: All Tech Electronics quotation ATE-93-26-27 (01-Dec-2026), Robokits RKI-1248 drawing (18-08-2017),
vegadrones.in MTF-02P listing (reseller page), Robokits Rhino IG32 listings. [E] = estimate, [U] = unverified.
Owned and not in the quotation: Raspberry Pi 5, Arduino Mega 2560, BNO085, RPLiDAR.

## 1. Parts and specs

| Part | Qty | Specs used | Sim / code |
|---|---|---|---|
| Rhino 12 V 60 RPM 40 kg.cm IG32 heavy-duty planetary motor | 6 | 12 V, 60 RPM no-load, 40 kg.cm rated, 0.8 A no-load, 7.5 A max load (Robokits listing of the 60 RPM encoder version; stall current not stated). **No encoder** | Firmware already open loop, V_FULL_DUTY 0.628 m/s. `encoder_cpr` unused. Real rover speed source = motor model + flow (`speed_source:=fused`/`flow`) |
| BTS7960 43 A module | 4 in the quotation; 6 in hand (owner confirmed 2026-12-08) | One module = one full H-bridge = one motor channel. ~15 A continuous without forced cooling [E] | 6 modules, one per motor, 3 per PWM pair (left 5/2, right 6/7). See section 3 and `docs/bringup/WIRING_HARNESS.md` |
| RKI-1248 servo | 5 | 6-8.4 V, stall 15.5 kg.cm (1.52 N.m) at 6 V, 19.5 kg.cm (1.91 N.m) at 8.4 V, 0.17 s/60 deg at 6 V, 180 deg, 60 g, 40x20x40.5 mm. Stall current not stated | `servo_effort_nm` 1.1 -> 1.52 (URDF effort, grasp torque check). Lift pose 0.88 N.m = 58 % of 1.52 |
| Pro-Range IFR32650 4S2P LiFePO4 | 1 | 12.8 V nominal, 12 Ah, 3C = 36 A continuous, 14.6 V full, 10 V cutoff | Sim battery stays 12.0 V = motor rating (the motor model and the plant relay scale by V/12; a different sim value would bias the flow scale learning) |
| MicoAir MTF-02P flow + ToF | 1 | 5 V, 40 mA, UART 115200 LVTTL, MicoLink/MAVLink/MSP, 50 Hz, ToF 2 cm-6 m (2 cm accuracy < 2 m), flow FOV 42 deg, works > 8 cm, max 7 m/s at 1 m, needs > 60 lux | Sim: 50 Hz, 0.08-6 m: matches. At the 0.12 m mount the max speed is about 7 x 0.12 = 0.84 m/s [E, linear in height]: above the 0.6 m/s cap, but thin. Mount higher if possible |
| FINGERS 722 webcam | 1 | 720p (one retailer says FHD). **FOV not published** | Sim camera is 640x360 px, HFOV 1.229 rad (`robot_geometry.yaml`, an ASSUMED 78 deg diagonal). Measure the FOV before changing it |
| 12 A 300 W buck, 7-32 V in, 0.8-28 V out | 2 | Cheap "12 A" modules run about 8 A continuous without a fan [E] | Rails, section 2 |
| 16 mm mushroom E-stop, latching, 3-pin | 1 | Single-pole; contacts COM + NC used (healthy = closed) | Hardware drive disable (from 2026-12-09): between net 5V-LOG and net EN-ESTOP, which feeds R_EN and L_EN of all 6 BTS7960 modules. Pressed, cut wire or dead logic buck: enables go low, motors coast, no software in the path. The Mega reads it on pin 30 (LOW = healthy) through an NPN inverter (2N2222 or BC547 class, ASSUMED) |
| SRA-12VDC-CL 20 A relay | 2 | 20 A contact | Not used by default (see section 3) |
| 2-ch 3.3/5 V level shifter | 2 | | MTF-02P TX -> Mega RX1; BNO085 I2C if not 5 V tolerant |
| JST-SH 1 mm 4-pin leads | 4 | | MTF-02P (SH1.0-4P), BNO085 Qwiic |
| 5 A CC/CV lithium charging module | 1 | | **Set CV to 14.4-14.6 V (4S LiFePO4), not 16.8 V (4S Li-ion).** It needs an input supply above the CV voltage |
| Wire 12/14/16 AWG 4 m each, terminals, perfboards | | | 12 AWG battery bus, 14 AWG drivers/motors, 16 AWG buck inputs |

## 2. Rails: is a buck missing?

| Rail | Load | Buck |
|---|---|---|
| Drive | 6 motors through the BTS7960s | none, battery direct |
| Pi 5 (+ LiDAR, Mega, webcam on Pi USB) | 5.1 V x 5 A = 25.5 W | **Own 4-cell battery shield on the Pi (owner, 2026-12-08; model not stated).** Not on the motor bus, no buck. Set `usb_max_current_enable=1` in config.txt when fed from the 5 V pins [U]. Buck 1 is therefore free: reuse as the 5 V logic buck for the module VCC / EN lines (recommended, 5.0 V ASSUMED) |
| Servos | RKI-1248 stall current not stated; similar 20 kg.cm servos draw about 2.5-3 A at stall [E]. All 5 stalled: about 15 A. Realistic peak: shoulder + elbow holding, gripper squeezing (a stall), waist/wrist moving: about 7-8 A [E] | buck 2 at 6.0 V |

Two bucks cover the two rails, so no rail is without a buck. But one cheap "12 A" buck (about 8 A real) for all 5 servos has
no margin at the realistic peak, and the Pi must never share the servo rail (servo current steps reset the Pi).
**Recommendation: buy one more buck of the same model** (Rs 275): servos split over two bucks (shoulder + elbow on one;
waist, wrist, gripper on the other), Pi alone on the third. Add 2200 uF / 16 V at each servo buck output.
Start the servo rail at 6.0 V (the sim uses the 6 V torque). Go up to 7.4 V only if torque is short: current and heat go up too.

## 3. "Better motor driver for the servo stall current?"

No motor driver is needed for the servos. A hobby servo has its own driver inside; the Mega only sends the 50 Hz signal.
The BTS7960 modules are for the DC drive motors only. The servo stall current is a **power rail** problem (section 2), not a
driver problem. To keep the gripper stall current low, command the gripper only to the angle that just closes on the payload.

Drive motors: 6 x 7.5 A max load = 45 A. That is above the battery 3C rating (36 A) and above one 20 A relay.
- **E-stop design (2026-12-09): no relay by default.** The E-stop is a hardware drive disable: one switch in the 5V-LOG path to EN-ESTOP (R_EN and L_EN of all 6 modules, 12 pins), a 10 k pull-down holds EN-ESTOP low, VCC of the modules stays on 5V-LOG. The motors coast. The battery power stays live on B+ / M+ / M-, and if a BTS7960 output stage fails shorted, that motor can still run.
- The two SRA-12VDC-CL 20 A relays are therefore not used by default: 20 A is too small for the 45 A worst-case trunk (one relay per side, 3 x 7.5 = 22.5 A max load per side, is marginal).
- OPTION only if the Robofest/IGVC rulebook needs a real power cut (rulebook text NOT checked, UNVERIFIED): one 12 V automotive relay of 40 A or more in the BUS+ feed of the 6 branch fuses (not the logic buck input), coil driven from EN-ESTOP through a transistor, 1N4007 across the coil. Not in the default build, not in the quotation, not drawn.
- Per side, 3 BTS7960 modules on the same PWM pair, one per motor (7.5 A max load each, well under ~15 A uncooled). The old 2 + 1 split is dropped.

## 4. Not in the quotation (from docs/BOM_FINAL.md)

- Main fuse 30-40 A + holder, branch fuses (10 A per driver: the owner has 6 with inline holders; 10 A per servo buck input; 2 A logic buck input ASSUMED; no Pi buck fuse: the Pi has its own battery shield). **No fuse at all is in the quotation.**
- Current sensor for the gripper (firmware reads A0 as an ACS712-style sensor, 2 A/V): ACS712-5A or INA219. Without it the grip check fails every pick.
- XT90-S / XT60 connectors, 2200 uF caps + TVS on the rails, 30 k / 10 k divider for A1 (battery), Pi 5 active cooler.

## 5. Open items

- Webcam FOV: measure it (a ruler at a known distance), then set `camera_hfov`, `camera_width_px`, `camera_height_px`,
  `camera_focal_px` in robot_geometry.yaml. A narrower FOV changes the lane, sign and payload tuning and the arm-in-view mask.
- On a full LiFePO4 pack (14.6 V) 100 % duty runs the motors 22 % above their 12 V rating; a firmware duty cap of 12 / V_batt is a follow-up.
- (Fixed 2026-12-06: CLAUDE.md and AGENTS.md now list Rhino IG32 without encoders, 4 BTS7960 modules and RKI-1248. Changed 2026-12-08: 6 modules, one per motor.)
