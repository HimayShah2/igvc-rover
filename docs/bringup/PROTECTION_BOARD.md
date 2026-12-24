# Electrical protection board: design, diagrams, BOM and need ratings

> **RECOMMENDATION, NOT BUILT, UNVERIFIED.** Nothing here was wired, measured or run. No code was changed. Every part value that does not come from the repo is marked **UNVERIFIED** (from memory, check the data sheet) or **ASSUMED**. Prices are **estimates** (INR, no live price was fetched). Where the harness already has a part, this file says "already in harness" and does not count it twice.

> **SUPERSEDED IN PART, 2026-12-17.** Sections 3 to 8 now describe the MD20Amp (2026-12-24). The owner replaced the 6 BTS7960 modules by 2 Rhino MD20Amp single-channel drivers (one per side, 3 motors in parallel). The text and the diagrams below were written for 6 BTS7960 modules with `RPWM`/`LPWM`/`R_EN`/`L_EN`. Read them with these changes (details: `WIRING_HARNESS.md`, `WIRING_NETLIST.md`, Figures 7, 10, 14):
>
> | Item in this file | Now |
> |---|---|
> | F2 to F7, 10 A per module | 2 driver fuses (30 A RECOMMENDED, owner decides) + 6 motor-lead fuses (10 A, owned) |
> | Pins 5, 2, 6, 7 = RPWM / LPWM, 3 inputs per pin | pins 5 / 6 = `PWM`, pins 2 / 7 = `DIR`, ONE driver input per pin. No fan-out: U7 buffer is not needed |
> | E-stop on `R_EN`, `L_EN` of 6 modules | E-stop on `SLP` of 2 drivers (UNVERIFIED: needs the pin; fallback: K1 contactor in the battery feed, then ESSENTIAL) |
> | U8 logic buck 5V-LOG, F8, C21 | removed. The left driver `5V` pin (net `5V-DRV`) feeds the E-stop switch only |
> | BTS7960 voltage limits (27.5 V, 40 V) | MD20Amp supply range 6 to 30 V (manual; board UNVERIFIED), NO reverse-polarity protection: add a check, a reversed lead destroys the driver |
> | Module GND to `B-` tie | driver control `GND` to power `GND` tie (meter it) |
> | Motors COAST when disabled | PWM low = BRAKE; only `SLP` low frees the motors (UNVERIFIED) |
>
> The figures `protection_*` (PNG / SVG, made by `tools/docs/gen_protection_diagrams.py`) were regenerated 2026-12-24 with MD20Amp labels, but keep the old layout in P1, P2, P3 and P8 (6 motor rows, the logic buck): NOT redrawn. The BOM (section 12) and the must-buy list (section 13) are NOT recomputed (MD20Amp price not in the repo).

Owner question: "make the circuit diagrams for the components along with BOM, and how much do I need them for proper functioning and protection".

Ground truth used: `docs/bringup/WIRING_HARNESS.md`, `WIRING_CARD.md`, `docs/BOM_FINAL.md`, `docs/INVENTORY_FINAL.md`, `firmware/mega_controller/include/config.h` (now with the Pi-tested ultrasonic pins, see section 11), `docs/mega_protocol.md`, `CLAUDE.md`. Diagrams are made by `tools/docs/gen_protection_diagrams.py` (matplotlib, black on white; `schemdraw` is not installed and `pip` is not available). Designators in the diagrams match the BOM in section 12.

## Need ratings (how to read them)

| Rating | Meaning |
|---|---|
| **ESSENTIAL** | Without it the rover can burn, destroy a module, or cannot run safely. Buy before first power. |
| **RECOMMENDED** | Cheap, removes a real failure mode. Fit it unless you have a reason not to. |
| **OPTIONAL** | Fit only if a bench check shows a problem, or for extra margin. |

## 1. Overview

![Figure P0: overview](diagrams/protection_00_overview.png)

Summary of every item and its rating:

| # | Circuit | Item | Rating | Reason in one line |
|---|---|---|---|---|
| 1 | Main path | F1 main fuse | ESSENTIAL | protects the 12 AWG trunk from a bus short |
| 1 | Main path | SW1 master switch | ESSENTIAL | service isolation of the whole bus |
| 1 | Main path | F2 to F7, 10 A (owned) | ESSENTIAL | one motor-lead or driver fault must not take the bus |
| 1 | Main path | J1 XT90-S anti-spark | ESSENTIAL (with C1) | C1 is a dead short for the first milliseconds |
| 1 | Main path | BB1 / BB2 bars | ESSENTIAL | one plus node, one star ground |
| 1 | Main path | K1 power-cut contactor | RECOMMENDED (ESSENTIAL if the rulebook says so) | E-stop today only disables the bridges |
| 2 | Bus surge | C1 2200 uF 35 V | ESSENTIAL | takes inductive energy when the battery path opens |
| 2 | Bus surge | D1 TVS | ESSENTIAL | clamps below the MD20Amp supply limit (30 V) |
| 3 | Motor noise | C2 to C7, 100 nF at each motor | RECOMMENDED (already in harness) | brush noise into the PWM and I2C lines |
| 3 | Motor noise | C8 to C19, 47 nF to case | OPTIONAL | common-mode noise only |
| 3 | Motor noise | diode across a motor | FORBIDDEN | shorts the bridge |
| 4 | PWM pins | R1 to R4 330 ohm series | RECOMMENDED | edge damping, short protection |
| 4 | PWM pins | R5 to R8 10 k pull-down | RECOMMENDED | line stays low while the Mega resets |
| 4 | PWM pins | D2 to D5 Schottky clamps | OPTIONAL | long cables beside motor leads only |
| 4 | PWM and DIR pins | U7 SN74HC244 buffer | OPTIONAL (not needed on the numbers) | load is 1 mA of 20 mA (input current UNVERIFIED) |
| 5 | Battery sense | R20/R21 divider | ESSENTIAL (already in harness) | the firmware reads A1 |
| 5 | Battery sense | C20 100 nF | RECOMMENDED (already in harness) | ADC sample charge, noise |
| 5 | Battery sense | D10 clamp | RECOMMENDED | bus spike would put 6.3 V on A1 |
| 6 | E-stop | SW2, R_PD, R_B, Q1 | ESSENTIAL (already in harness) | drive disable and pin 30 sense |
| 7 | Ground | star ground, one Mega GND wire, meter check | ESSENTIAL (no parts) | wrong ground paths cause noise and resets |
| 8 | Logic rails | U8 buck, F8 2 A: NOT fitted (2026-12-17) | see section 9 | the MD20Amp makes its own 5 V (UNVERIFIED) |
| 8 | Logic rails | C21, C23 | not needed (no 5V-LOG rail) | removed 2026-12-24 |
| 8 | Logic rails | U9 USB isolator | OPTIONAL | breaks the Pi-to-motor ground path |
| 9 | Sensors | U10 level shifter for the BNO085 | ESSENTIAL unless the breakout is 5 V tolerant | Wire library pulls SDA/SCL to 5 V |
| 9 | Sensors | U10 for the MTF-02P TX | RECOMMENDED | 0.3 V logic margin only |
| 9 | Sensors | R23 to R27 echo series | OPTIONAL | 1 m cables |

## 2. Main power path

![Figure P1: main power path](diagrams/protection_01_power_path.png)

**Why.** Every fault current must be cut by a fuse sized for the wire behind it. The chain is the one already in the harness (WIRING_HARNESS 4.1): battery, XT90-S, main fuse, master switch, BUS+ bar, six 10 A fuses, XT60, `B+`. The K1 contacts are the only addition (section 7).

**Current numbers (show the sums).**
* 6 motors at the listed max load: 6 x 7.5 A = **45 A**. Pack: 3C x 12 Ah = **36 A**. BMS: **40 A**. So the pack and BMS, not the fuse, limit the real current. A 45 A bus fault is impossible from a 40 A BMS, but a short can still exceed 40 A for the BMS reaction time.
* Model currents (BOM_FINAL section 4, estimates): flat 9 A, 30 deg ramp 25.7 A, 50 deg ramp 36.9 A.
* **Stall current is not stated** for the Rhino IG32. Do not size from a guess: measure it (bench supply with a current limit, wheel blocked, 1 s).
* F1 = 30 A (BOM first choice). It holds the 30 deg ramp (25.7 A) and opens on a long 50 deg climb (36.9 A). F1 = 40 A holds both and matches the BMS; 12 AWG silicone carries it (ampacity table not checked here: UNVERIFIED). Decide after the measurement. A 40 A manual-reset breaker in place of F1 + SW1 is a possible swap (about Rs 600 to 900, estimate, not in the BOM).
* F2 to F7 = 10 A = 10 / 7.5 = 1.33 x the max load. A stalled motor opens its own fuse long before F1 sees 30 A (coordination: one fuse at 20 A for seconds, the main fuse at 30 A never). Six fuses add to 60 A: normal, F1 protects the trunk and F2 to F7 protect each lead.
* Fuse type of the owned inline holders (blade or glass) is UNKNOWN. A slow-blow type is better for the motor start surge.

**Wire gauge per segment (ampacity of silicone wire is UNVERIFIED; the fuse protects the wire).**

| Segment | Wire | Current | Length (ASSUMED) | Drop (show the numbers) |
|---|---|---|---|---|
| P1 BT1+ to J1 to F1 | 12 AWG | 37 to 45 A | 0.3 m | part of the total below |
| P2 F1 to SW1 to BB1 | 12 AWG | 37 to 45 A | 0.5 m | |
| P3 BT1 minus to GS1 | 12 AWG | 37 to 45 A | 0.8 m | total path 1.6 m x 5.21 mOhm/m = 8.3 mOhm; x 37 A = 0.31 V; x 45 A = 0.38 V |
| BB1 to F_DRV_L/R to driver `VCC` (and F2..F7 to motors) | 14 AWG | 7.5 A | 0.4 m | 0.8 m (out and back) x 8.28 mOhm/m x 7.5 A = 50 mV |
| Module `M+`/`M-` to motor | 14 AWG | 7.5 A | per chassis | same order |
| C1 and D1 to BB1/BB2 | 14 AWG, under 10 cm | TVS peak 24 A | 0.1 m | keep short: wire inductance adds to the clamp voltage |
| F8 to U8 buck input | 16 AWG | (removed, no buck) | - | |
| R20 divider tap | solder R20 directly at the BB1 lug | 0.4 mA | 0 | no unprotected wire between the bar and R20 |
| E-stop, EN-ESTOP, PWM, sensors | 22 to 26 AWG | mA | | |

**XT90-S anti-spark (J1).** C1 (2200 uF) is empty when the pack is plugged in, so the first microseconds are a short circuit limited only by wire resistance (about 8 mOhm: 12.8 V / 0.008 = 1600 A peak, a spark and contact pitting). The XT90-S has a small resistor path that closes first. Rated ESSENTIAL because C1 is ESSENTIAL. The precharge resistor value of the supplied part is not in the repo: read its data sheet (UNVERIFIED).

**K1 contactor (optional).** See section 7. If it is fitted, the logic buck tap and the A1 divider tap must move to the node before K1 (the node "BUS-SW"), otherwise the E-stop kills its own supply and the A1 reading.

## 3. Bus surge protection

![Figure P2: bus surge protection](diagrams/protection_02_bus_surge.png)

**Why.** The MD20Amp supply range is 6 to 30 V (CLAUDE.md section 1, from the Rhino manual; the board is **UNVERIFIED**). The driver has NO reverse-polarity protection: a reversed lead destroys it. The pack is 14.6 V full, so there are 15.4 V of margin to the 30 V limit. Spikes come from motor inductance and from an open battery path.

**Regen and back-EMF, with numbers.**
1. *Coasting back-EMF.* A spinning motor is a generator. The Rhino IG32 is 12 V at 60 RPM no-load, so at the top speed (0.74 m/s, `V_FULL_DUTY_M_S`) its EMF is near 12 V, which is below the 12.8 V pack: the body diodes do not conduct, nothing flows into the bus. Downhill, faster than 0.74 m/s, the EMF can exceed the bus and the current flows into the battery.
2. *Battery path opens while driving.* A BMS over-current or over-voltage cut, a blown F1, or an unplugged J1 leaves the bus floating. The motor inductance current (ASSUMED L = 2 mH per motor, UNKNOWN) must go somewhere: 6 x 1/2 x 2e-3 x 7.5^2 = **0.34 J**. With only C1 (2200 uF) the bus rises to V = sqrt(12.8^2 + 2 x 0.34 / 2.2e-3) = **21.7 V**. That is under the 30 V MD20Amp limit (**UNVERIFIED** on this board), with no other load on the bus and with C1 alone. A regen downhill on a FULL pack (14.6 V) can trip the BMS charge path and cause exactly this case: start downhill with a part-charged pack.
3. *E-stop with the bridges at full current.* The enable cut opens all bridges at once; the freewheel current goes through the body diodes into the bus and the battery. With the battery connected it is absorbed. Without it, case 2.

**TVS check (values UNVERIFIED, from memory; confirm on the data sheet).**

| Part | Stand-off VRWM | Breakdown VBR at 1 mA | Clamp VC at Ipp | Verdict against 14.6 V full and 30 V |
|---|---|---|---|---|
| P6KE18A (600 W) | 15.3 V | 17.1 to 18.9 V | 25.2 V at 24 A | 14.6 V is 0.7 V under stand-off: no leakage; clamp 4.8 V under 30 V |
| SMBJ15A (600 W, BOM_FINAL choice) | 15.0 V | 16.7 to 18.5 V | 24.4 V at 24.6 A | 14.6 V is 0.4 V under stand-off (less margin if a charger overshoots 14.8 V); clamp 5.6 V under 30 V |
| 1.5KE18A (1500 W, option) | 15.3 V | 17.1 to 18.9 V | 25.2 V at about 59 A | same voltages, 2.5 x the surge energy |

Choice: **P6KE18A** (more stand-off margin, through-hole so it solders to a lug). The SMBJ15A of BOM_FINAL is acceptable; the clamp is about 0.8 V lower, the stand-off margin 0.3 V smaller. A TVS only absorbs short pulses: a sustained over-voltage (charger fault) can short it. F1 is the backup. Charge with a CV-limited 14.6 V charger (BOM charger: 14.6 V 5 A).

**C1.** 2200 uF, **35 V** (not 25 V): the TVS clamps at 24.4 to 25.2 V, so a 25 V part would sit at its limit exactly when it works. BOM_FINAL lists "2200 uF 25 V": change it. Low ESR, 105 C, ripple current 2 A or more (the 20 kHz switching of six bridges; the exact ripple is UNKNOWN). Mount on BB1/BB2, leads under 10 cm. The modules may carry their own caps (UNKNOWN): check, do not rely on them.

**Rating.** C1 ESSENTIAL, D1 ESSENTIAL: Rs 156 in total (estimate), the 25 V and SMBJ15A parts of BOM_FINAL (Rs 180 for 3+3) are the same money.

## 4. Motor noise

![Figure P3: motor noise](diagrams/protection_03_motor_noise.png)

**Why the capacitor.** Brush arcing puts broadband noise on the motor leads and into the PWM and I2C wires. 100 nF across each motor at the motor end (C2 to C7) is already in the harness (WIRING_HARNESS 5.3: "0.1 uF across each motor"): **do not double it**. Rated RECOMMENDED. Use 50 V X7R ceramic, leads as short as possible.

**Optional case capacitors.** Two 47 nF 100 V ceramics, one from each motor terminal to the motor case (C8 to C19, 12 in all) cut common-mode noise. OPTIONAL. Fit them only if the case is tied to chassis and the IMU or the ultrasonic echoes show noise.

**Why NO diode across the motor.** The MD20Amp is an H-bridge on one channel: its outputs MA and MB are driven to both polarities (forward, reverse, and PWM by the PWM and DIR inputs). A diode across the motor is forward biased in one drive polarity, so it shorts the active output to the other and the supply sees a short through the bridge. The inductive current already has a path through the driver's own freewheel diodes (panel A of the figure is a generic H-bridge; the MD20Amp internal diodes are **UNVERIFIED**). A flyback diode is for a motor driven in one direction by a single switch only.

## 5. Mega PWM and DIR pins 5, 2, 6, 7

![Figure P4: PWM lines](diagrams/protection_04_pwm_lines.png)

Pins (config.h, Mega 2560): PWM left 5 (`PIN_LEFT_PWM`), DIR left 2 (`PIN_LEFT_DIR`), PWM right 6 (`PIN_RIGHT_PWM`), DIR right 7 (`PIN_RIGHT_DIR`). PWM is 20 kHz on Timer3 and Timer4 (`PWM_TOP` 400). Each pin drives ONE input of ONE MD20Amp (one driver per side, 3 motors in parallel). No fan-out.

**Load check (numbers).** The MD20Amp input current is NOT in the repo. Assume 0.5 mA at 5 V (**UNVERIFIED**, the same figure used before for the old module). Load per pin = 0.5 mA, plus the 10 k pull-down R5 at 5 V: 0.5 mA, total 1 mA. The ATmega2560 recommended continuous pin current is 20 mA (absolute maximum 40 mA; UNVERIFIED from memory). Margin = 20 / 1 = 20 x. Read the input current from the board or measure it before first power.
**Edge check.** C load about 3 x 20 pF + 1 m x 50 pF = 110 pF (ASSUMED). With R1 = 330 ohm: tau = 330 x 110 pF = 36 ns, rise 2.2 tau = 80 ns against a 50 us period: no effect on 20 kHz PWM. Without R1 the edge current is C dV/dt = 110 pF x 5 V / 20 ns = 28 mA peak, above the 20 mA recommended: R1 caps it at 5 V / 330 = 15 mA.
**Verdict: the SN74HC244 buffer is not needed** on the numbers (OPTIONAL). Use the bench check (section 14, step 11) to decide: add U7 only if the waveform at the MD20Amp input is bad.

**Series resistor R1 to R4 (330 ohm, 220 to 470 ohm range).** Limits the edge current and a short on the cable. RECOMMENDED.

**Pull-down R5 to R8 (10 k) on the driver side.** While the Mega resets or boots its pins float as inputs. A floating PWM or DIR line could drive a motor side; PWM low brakes the motors (MD20Amp: PWM low = brake, **UNVERIFIED** on this board). 10 k holds each line low. At 5 V the series divider is 10 k / (10 k + 330) = 4.84 V high level: fine. RECOMMENDED.

**Schottky clamps D2 to D5 (BAT85 to Mega 5V).** Catch an inductive or ESD spike on a long cable above 5.3 V. A clamp to GND is the same idea for negative spikes (BAT85 anode to GND): OPTIONAL, not drawn. D2 to D5 are rated OPTIONAL.

**NO series diodes.** A series diode in a PWM line drops 0.3 V (Schottky) to 0.7 V (silicon) from the high level, narrows the logic margin and slows the falling edge (the line is released, then pulled down only by R5). It adds no protection a resistor does not give. The MD20Amp input protection is **UNVERIFIED** (read the board). Use R1 to R4.

**Optional U7 (SN74HC244N).** One chip holds all 4 lines (two 4-bit groups, 8 gates). `1A1..1A4` from the 4 lines after R1 to R4, `1Y1..1Y4` to the 3 modules each; `/1OE` and `/2OE` to GND; unused inputs to GND (never float); VCC pin 20 from **5V-LOG** (not the Mega 5V), pin 10 to GND, 100 nF (C22) at the pins. R5 to R8 move to the buffer inputs. The HC family needs VIH 3.5 V at 5 V; the Mega VOH is 4.2 V or more: fine (UNVERIFIED). If 5V-LOG is on while the Mega is off, the pull-downs keep the inputs low.

## 6. Battery sense on A1

![Figure P5: battery sense](diagrams/protection_05_battery_sense.png)

Already in the harness: R20 30 k (top), R21 10 k (bottom to the Mega GND), C20 100 nF at A1. Ratio = (30 k + 10 k) / 10 k = **4.0**, which is `BATTERY_DIVIDER_RATIO` in config.h (a placeholder: the real ratio must be measured).

**Check (show the numbers).**
* 14.6 V full: 14.6 x 10 / 40 = **3.65 V**. Under the 5 V ADC reference: ok (headroom 1.35 V).
* 12.8 V nominal: 3.20 V. 10 V cut-off: 2.50 V.
* ADC step = 5 V / 1023 = 4.89 mV at the pin = 19.6 mV per count at the bus.
* Source impedance = 30 k || 10 k = 7.5 k. The AVR advice is 10 k or less: ok, and C20 supplies the sample charge.
* Drain = 14.6 V / 40 k = 0.37 mA continuous (the divider hangs on the bus after SW1, so it is off with SW1).

**Clamp D10 (new, RECOMMENDED).** A bus spike to the TVS clamp (25.2 V) would put 25.2 x 0.25 = 6.3 V on A1, above the 5.5 V (VCC + 0.5 V) pin limit. D10 (BAT85, anode on A1, cathode on the Mega 5V pin) holds it near 5.3 V. Clamp current = (25.2 - 5.3) / 30 k - 5.3 / 10 k = 0.66 mA - 0.53 mA = 0.13 mA: harmless. No series resistor is needed: R20 is the limiter. Use 1 % resistors (the reading error is the resistor error, 1 % of 14.6 V = 0.15 V).

## 7. E-stop

![Figure P6: E-stop as wired in the harness](diagrams/protection_06_estop.png)

**As wired now (WIRING_HARNESS section 7, changed 2026-12-17).** `EN-ESTOP` goes to the `SLP` pin of both MD20Amp drivers (2 pins; the `SLP` pin is **UNVERIFIED** on this board) with a 10 k pull-down (R_PD). R_B (10 k) feeds the base of Q1; the collector is pin 30 (INPUT_PULLUP). The 5 V for the switch `COM` comes from the left driver's `5V` pin (net `5V-DRV`, **UNVERIFIED** for this use). Healthy: `EN-ESTOP` 5 V, Q1 on, pin 30 LOW. Pressed, wire cut, or driver 5 V dead: `EN-ESTOP` low, Q1 off, pin 30 HIGH = E-stop (`ESTOP_ACTIVE_LEVEL HIGH`).

**How it cuts the drivers.** It cuts the `SLP` (enable) pins only. The owner's note says the `SLP` path frees the motors (**UNVERIFIED**; PWM low alone brakes). It does **not** cut battery power (B+ stays live). The harness has **no hardware power cut** unless K1 is fitted (section 7, optional).

**Check that the SLP line goes low enough when pressed.** The `SLP` input threshold is **UNVERIFIED** (not in the repo). The risk is a driver board with a pull-up on `SLP`: with an open switch the line may stay high. Measure the voltage at TP1 with the switch open and pressed. If it does not go low enough, lower R_PD (1 k first) and measure again; if that is not enough, fit K1 below (it does not depend on the pin thresholds).
* V(EN-ESTOP, open) = 5 V x R_PD / (R_PD + Rpu / 12).
* Rpu = 10 k: Rpu / 12 = 833 ohm, V = 5 x 10 k / 10.83 k = **4.6 V**. That FAILS (the drivers stay enabled).
* To reach 0.8 V you would need R_PD = 0.19 x Rpu / 12 = **159 ohm** (closed-switch current 5 V / 159 ohm = 31 mA, acceptable for the switch).
* If the bench shows more than 0.8 V at TP1: lower R_PD to 1 k first, then re-measure; if that is not enough, fit K1 below (it does not depend on the pin thresholds).

**Optional power cut (RECOMMENDED, ESSENTIAL if the rulebook demands it).**

![Figure P6b: optional contactor](diagrams/protection_06b_estop_contactor.png)

K1 is a 12 V automotive relay, 80 A contacts, in the BUS+ feed of F2 to F7. Q2 (IRLZ44N, logic level) switches the coil low side from `EN-ESTOP`; D11 absorbs the coil kick. The divider tap (R20) stays before K1; the logic buck tap (F8) is no longer fitted. Why: a shorted bridge output (a known H-bridge failure mode) keeps a motor running with the enables low; only a power cut stops it. The Robofest 6.0 / IGVC E-stop wording was NOT read: **open question for the owner**.
* The two SRA-12VDC-CL 20 A relays of the INVENTORY are too small (45 A trunk worst case). One 80 A relay is the minimum.
* Closing K1 charges C1: peak current about 12.8 V / (wire + contact resistance) = 100 A class for milliseconds. 80 A relays are made for lamp and motor loads; contact life under this inrush is UNVERIFIED. If the contacts weld, add a 10 ohm 5 W precharge path in a later revision.
* Coil current 0.15 to 0.3 A (UNVERIFIED): Q2 does not need a heatsink.

## 8. Grounding

![Figure P7: star ground](diagrams/protection_07_grounding.png)

No parts to buy: this is wiring discipline (rating ESSENTIAL, cost Rs 0).
* One star ground GS1 (BB2) next to the battery minus. Battery minus, the two driver `B-` returns, C1/D1, the buck 0 V and ONE logic wire from the Mega GND all meet there.
* The harness today carries the logic ground to each MD20Amp `GND` pin (pinout **UNVERIFIED**) AND the motor returns through `B-`. If the board ties logic `GND` to `B-` (to be checked), the driver grounds form loops through the thin logic wire. Voltage differences between the `B-` leads are tens of mV (one lead: 50 mV at 7.5 A, section 2), a 24 AWG ground wire at 84 mOhm/m is the weak path. The harness option O-3 (one 18 AWG wire Mega GND to the star stud) puts a strong path in parallel. Use equal-length `B-` leads.
* **Check with a meter: does the MD20Amp logic GND connect to B- on the board?** (power off, ohms from the driver `GND` to its `B-`). If NOT tied, the logic ground floats relative to the power ground and the PWM has no reference: stop.
* Motor returns never go through the logic harness. Signal wires stay 5 cm from motor leads.
* The Pi has its own battery. Its only ground path is the USB cable U1 (with ferrite) to the Mega GND. No second wire between the two batteries (ground loop). Optional U9 isolator: section 9.

## 9. Logic rails

![Figure P8: logic rails](diagrams/protection_08_logic_rails.png)

* **5V-LOG: the buck is NOT fitted (2026-12-17).** The MD20Amp drivers make their own 5 V (**UNVERIFIED** for use on this board). The E-stop switch `COM` and the optional U7 take their 5 V from the left driver's `5V` pin (net `5V-DRV`). The 12 V to 5.0 V buck U8 and its fuse F8 are removed. If a separate logic 5 V is ever added, it is a new decision and needs a 2 A fuse on its tap.
* **Kept apart from the Mega USB 5 V (5V-SENS).** The Mega is powered from the Pi USB (about 0.1 A). Any driver logic 5 V line on that path would load the Pi supply; a short would pull the Pi down. Never join the driver 5 V net to the Mega 5V pin (harness section 3.3).
* **Pi on its own pack.** The Pi has its 4-cell shield. Shield model and cell type are not stated (owner).
* **U9 USB isolator (OPTIONAL).** The USB cable U1 is the only ground link between the Pi and the motor system. Motor noise rides on that ground into the Pi. An isolator (full-speed, with its own isolated 5 V for the Mega side) breaks it. Needed only if the bench shows Pi resets, USB drops or `vcgencmd get_throttled` flags with the motors running. Price is a wide estimate (Rs 1000 to 2500). The Mega then gets its 5 V through the isolator: check its output current covers the Mega plus the sensors (about 0.28 A estimate).

## 10. Sensor lines

![Figure P9: sensor lines](diagrams/protection_09_sensors.png)

* **MTF-02P on Serial1 (pin 19 RX1).** The sensor TX is 3.3 V (UNVERIFIED). The ATmega2560 treats a high above 0.6 x 5 V = 3.0 V (UNVERIFIED): a 3.3 V signal has 0.3 V margin. A BSS138 shifter (U10, owned) gives a clean 5 V. Rated RECOMMENDED. Pin 18 (TX1) stays open (a 5 V TX into the sensor's 3.3 V RX would need a divider: 1 k / 2 k).
* **BNO085 on I2C (pins 20, 21).** The Arduino `Wire` library turns on the AVR internal pull-ups to 5 V. A 3.3 V-only BNO085 would see 5 V on SDA and SCL. The harness already uses a BSS138 shifter with VIN on the Mega 3V3 pin: **ESSENTIAL unless the breakout is documented 5 V tolerant** (type UNKNOWN). The shifter boards are owned (2); a 4-channel board is harness option O-4.
* **Ultrasonic echo pins (5 sensors).** ASSUMED HC-SR04 class, 5 V parts: the echo is 5 V into a 5 V Mega pin, no shifter. If a sensor is 3.3 V only (HC-SR04P class), power it from 3V3: its echo then reads as high only above 3.0 V on the Mega: scope it. A 5 V echo into a 3.3 V part would need a divider. A 1 k series resistor in each echo lead (R23 to R27) is OPTIONAL for 1 m cables. The sensor model is not in the repo.

## 11. Conflicts with the current harness and the Pi-tested config

1. **RESOLVED 2026-12-15: the worktree `config.h` now uses the Pi-tested pins** (ultrasonics 32 to 41, `MICOLINK_ENABLE 0`, MTF-02P on the Pi UART). Earlier text: the worktree copy had ultrasonic TRIG/ECHO on 27/29, 31/33, 35/37, 39/41, 43/45 and `MICOLINK_ENABLE 1`. Pi-tested copy (`/home/himayspc/pi_pull_2026-12-15/.../config.h`): ultrasonics on 32/33, 34/35, 36/37, 38/39, 40/41; `MICOLINK_ENABLE 0` and the MTF-02P wired straight to the Pi UART (`/dev/ttyAMA0`, 3.3 V LVTTL, no shifter). The PWM pins 5/2/6/7, pin 30, A1 and the I2C pins are the same in both. If the Pi-tested file is the real rover, figure P9 panel A is not needed and the ultrasonic pin numbers change. Applied: the Pi-tested pins. Figure P9 is regenerated with the new pins.
2. **BOM_FINAL lists "2200 uF 25 V + SMBJ15A".** A 25 V capacitor is under the TVS clamp (24.4 to 25.2 V). Use 35 V. P6KE18A is preferred over SMBJ15A (section 3). The BOM says "3+3": one C1 plus one D1 is enough; more caps are optional.
3. **Harness taps on BB1.** The divider tap and the servo buck tap on the BUS+ bar. With K1 fitted they must move before K1, or the E-stop removes the logic supply and the divider reading.
4. **E-stop.** The harness E-stop is a drive disable only (no power cut). K1 adds a power cut: that conflicts with the "no relay" decision of 2026-12-09 and costs Rs 439. It is rated RECOMMENDED, not default.
5. **Ground.** The harness ties the Mega GND to each MD20Amp logic `GND` (pinout **UNVERIFIED**) plus the driver `B-` leads. Section 8 recommends one dedicated GND wire (harness option O-3), after the meter check.
6. **R_PD 10 k** may be too weak if the drivers' `SLP` pin has a pull-up (section 7). The harness already lists this as a bench item.
7. The harness says the 10 A inline fuse type is UNKNOWN (blade or glass). Fuse DC ratings must cover 14.6 V.

## 12. BOM

All prices are **estimates** (INR). "Qty to buy" includes spares for small parts. Status says where the part already is. Totals are at the end.

| Designator | Part and exact spec | Qty needed | Qty to buy | Need rating | Purpose | Unit Rs (estimate) | Line Rs (estimate) | Status |
|---|---|---|---|---|---|---|---|---|
| J1 | XT90-S anti-spark connector pair (30 A+ continuous, built-in precharge resistor) | 1 | 1 | ESSENTIAL | stops the arc when the pack meets C1 (2200 uF) | 150 | 150 | BOM_FINAL 7.1 |
| F1 | Main fuse 30 A blade (maxi/ATO class) + inline holder, 12 AWG | 1 | 1 | ESSENTIAL | protects the 12 AWG trunk and the pack | 150 | 150 | BOM_FINAL 7.1 |
| F1s | Blade fuse kit 7.5/10/15/30 A (spares for F1 and F2-F7) | 1 | 1 | RECOMMENDED | a blown fuse in the field needs a spare | 150 | 150 | BOM_FINAL 7.1 |
| SW1 | Master switch, 40 A or more, rated for DC at 14.6 V | 1 | 1 | ESSENTIAL | isolation for service; whole bus off | 350 | 350 | BOM_FINAL 7.1 |
| BB1, BB2 | Bus bar 60 A (BUS+) and star ground bar/stud 60 A | 2 | 2 | ESSENTIAL | one + node, one star ground node | 150 | 300 | BOM_FINAL 7.1 (2 x 150) |
| F2-F7 | 10 A inline fuse with holder, one per motor lead (after the driver MA output) | 6 | 0 | ESSENTIAL | one motor-lead fault never takes the bus | 0 | 0 | OWNED |
| DRV_L, DRV_R | Rhino MD20Amp single-channel motor driver (Robokits), 6-30 V, 20 A continuous, PWM + DIR, NO reverse-polarity protection | 2 | 2 (check: the repo does not say if bought) | ESSENTIAL | one driver per side, 3 motors in parallel | not in repo | not priced | UNVERIFIED board pinout and price |
| F_DRV_L, F_DRV_R | Fuse 30 A blade + inline holder, 12 AWG (size ASSUMED, owner decides) | 2 | 2 | RECOMMENDED | driver supply fuse | not in repo | not priced | NEW |
| C1 | Electrolytic 2200 uF 35 V, low ESR, 105 C, radial (ripple 2 A or more) | 1 | 2 | ESSENTIAL | bus bulk and surge absorption | 60 | 120 | BOM_FINAL lists 25 V: change to 35 V |
| D1 | TVS P6KE18A, 600 W, unidirectional (SMBJ15A is the alternate) | 1 | 3 | ESSENTIAL | clamps spikes below the MD20Amp limit (30 V) | 12 | 36 | BOM_FINAL lists SMBJ15A |
| SW2 | E-stop mushroom switch, latching, COM + NC | 1 | 1 | ESSENTIAL | hardware drive disable (SLP pins, UNVERIFIED) | 300 | 300 | BOM_FINAL 7.1 / INVENTORY |
| R_PD, R_B, Q1 | 2 x 10 k resistor + 2N2222 or BC547 NPN | 1 | 1 | ESSENTIAL | E-stop pull-down, base resistor, pin-30 inverter | 20 | 20 | BOM_FINAL 7.1 (set) |
| U8 | Logic buck: NOT fitted (2026-12-24: the MD20Amp makes its own 5 V; the 2 owned bucks stay spare) | 0 | 0 | removed | none | 0 | 0 | removed |
| F8 | Fuse 2 A: NOT fitted (no logic buck) | 0 | 0 | removed | none | 40 | 0 | removed |
| R20, R21 | Resistor 30 k and 10 k, 1 %, metal film | 2 | 4 | ESSENTIAL | battery divider, ratio 4.0 | 2 | 8 | in harness |
| U10 | Level shifter BSS138 2-ch, 3.3/5 V (2 boards owned) | 2 | 0 | ESSENTIAL | BNO085 I2C (ESSENTIAL unless 5 V tolerant); MTF-02P TX (RECOMMENDED) | 0 | 0 | OWNED |
| C2-C7 | Ceramic 100 nF 50 V X7R across each motor at the motor | 6 | 6 | RECOMMENDED | motor brush noise | 3 | 18 | harness has 0.1 uF: already in harness |
| C20, C22 | Ceramic 100 nF 50 V X7R (A1 filter, U7 decoupling; C23 for the dropped 5V-LOG buck is not needed) | 2 | 4 | RECOMMENDED | filter and decoupling | 3 | 12 | C20 in harness |
| C21 | Electrolytic 100 uF 16 V: NOT fitted (no 5V-LOG rail) | 0 | 0 | removed | none | 6 | 0 | removed |
| R1-R4 | Resistor 330 ohm 1/4 W, PWM series | 4 | 10 | RECOMMENDED | edge damping, pin short protection | 1 | 10 | NEW |
| R5-R8 | Resistor 10 k 1/4 W, PWM pull-down | 4 | 10 | RECOMMENDED | holds PWM low while the Mega resets | 1 | 10 | NEW |
| D10 | Schottky BAT85 (or 1N5819), A1 clamp to Mega 5V | 1 | 2 | RECOMMENDED | keeps A1 below 5.3 V during a bus spike | 6 | 12 | NEW |
| D2-D5 | Schottky BAT85, PWM line clamp to Mega 5V | 4 | 6 | OPTIONAL | cable spike clamp | 6 | 36 | NEW |
| C8-C19 | Ceramic 47 nF 100 V X7R, motor terminal to case (2 per motor) | 12 | 12 | OPTIONAL | common-mode noise to the case | 4 | 48 | NEW |
| U7 | SN74HC244N DIP-20 + 20-pin socket | 1 | 1 | OPTIONAL | PWM buffer if the fan-out waveform is bad | 50 | 50 | NEW |
| R23-R27 | Resistor 1 k 1/4 W, ultrasonic echo series | 5 | 10 | OPTIONAL | cable ringing and ESD on 1 m leads | 1 | 10 | NEW |
| U9 | USB isolator (full speed, 5 V pass-through) for the Mega-Pi cable | 1 | 1 | OPTIONAL | breaks the Pi-to-motor ground path | 1500 | 1500 | NEW (estimate wide) |
| K1 | Relay 12 V coil, 80 A contacts (automotive, with socket) | 1 | 1 | RECOMMENDED | real power cut by the E-stop; ESSENTIAL if the rulebook says so | 350 | 350 | NEW (optional, BOM has 0) |
| Q2 | N-MOSFET IRLZ44N (logic level, TO-220) | 1 | 2 | RECOMMENDED | drives the K1 coil from EN-ESTOP (with K1) | 40 | 80 | NEW (with K1) |
| D11 | Diode 1N5408 (or 1N4007) across the K1 coil | 1 | 3 | RECOMMENDED | coil flyback (with K1) | 3 | 9 | NEW (with K1) |

Totals (estimate, INR; recomputed 2026-12-24 without the dropped F8, C21 and U8, and WITHOUT the 2 MD20Amp drivers and 2 driver fuses, whose prices are not in the repo): ESSENTIAL **1,434**; RECOMMENDED **657** (of which K1, Q2, D11 = 439, so 218 without the power cut); OPTIONAL **1,644** (of which U9 = 1,500); all rows **3,735**.

Not repeated here because they are already in BOM_FINAL and the harness: XT60 pairs (14), wire (12/14/16 AWG), ring terminals and ferrules, the USB cable with ferrite, the ultrasonic 100 uF capacitor, the divider capacitor C20 (counted once above), the 0.1 uF motor capacitors (counted as C2 to C7).

## 13. Minimum must-buy list (ESSENTIAL only)

| Designator | Part | Qty to buy | Rs (estimate) | Already in BOM_FINAL |
|---|---|---|---|---|
| J1 | XT90-S anti-spark | 1 | 150 | yes |
| F1 | 30 A blade fuse + 12 AWG holder | 1 | 150 | yes |
| SW1 | master switch 40 A DC | 1 | 350 | yes |
| BB1, BB2 | bus bar and star ground bar 60 A | 2 | 300 | yes |
| F2 to F7 | 10 A inline fuses | 0 (owned) | 0 | owned |
| C1 | 2200 uF 35 V low ESR (2 incl. 1 spare) | 2 | 120 | yes, but change 25 V to 35 V |
| D1 | P6KE18A (3 incl. 2 spares) | 3 | 36 | yes, but SMBJ15A in BOM |
| SW2 | E-stop mushroom | 1 | 300 | yes |
| R_PD, R_B, Q1 | 2 x 10 k + NPN | 1 set | 20 | yes |
| U8 | logic buck (owned) | 0 | 0 | owned |
| F8 | 2 A fuse: dropped with the logic buck | 0 | 0 | removed |
| R20, R21 | 30 k and 10 k 1 % (4 incl. spares) | 4 | 8 | in harness |
| U10 | level shifter BSS138 (owned 2) | 0 | 0 | owned |
| | **Total ESSENTIAL** (excludes the 2 MD20Amp drivers: price not in the repo) | | **1,434** | |

Of the 1,434: Rs 1,270 (J1, F1, SW1, bars, SW2, E-stop set) and Rs 156 (C1, D1) are already in BOM_FINAL (its "rail caps + TVS" line is Rs 180). **New money beyond BOM_FINAL: Rs 8** (R20/R21). The fuse kit (Rs 150), K1 set (Rs 439) and other RECOMMENDED parts (Rs 68) are extra, see section 12. The MD20Amp drivers and their 30 A fuses are not priced.

## 14. Bench checks (ordered)

Needs a multimeter and, for the first power-on, a bench supply with a current limit. Expected readings assume the parts above. **Power OFF, all fuses OUT** for steps 1 to 9.

1. **Battery, main fuse out.** BB1 to BB2: open circuit (over 1 Mohm, then slowly rising as the meter charges C1 if C1 is fitted).
2. **C1 polarity.** The `-` stripe on BB2 side, `+` on BB1 side.
3. **D1 (diode test, meter on diode range).** Cathode band to BB1, anode to BB2. Forward (anode +): about 0.5 to 0.8 V. Reverse: OL. If both ways read about 0.6 V or 0 V the part is shorted: replace.
4. **Divider.** BB1 to A1 node: 30 k (+/- 1 %); A1 node to Mega GND: 10 k; BB1 to GND: about 40 k.
5. **PWM and DIR resistors.** Each Mega pin 5 (PWM left), 2 (DIR left), 6 (PWM right), 7 (DIR right) to its MD20Amp input: about 330 ohm (+ the cable). Each input to GND: about 10 k.
6. **Driver GND tie.** Each MD20Amp `GND` to its `B-`: below 1 ohm (closed). If open, stop (section 8).
7. **Enable and E-stop continuity.** SW2 released: driver `5V` pin (`5V-DRV`) to `EN-ESTOP` closed; pressed: open. `EN-ESTOP` to GND: 10 k (R_PD) read as a resistor.
8. **Fuses.** F2 to F7 blades or glass in the holders, check the rating mark: 10 A. F1 30 A. F_DRV_L and F_DRV_R 30 A (size ASSUMED, owner decides).
9. **K1 (if fitted).** Coil resistance 40 to 80 ohm (12 V / 0.15 to 0.3 A). Contacts open with no power.
10. **First power, bench supply at 12.8 V, limit 2 A, drivers NOT connected to B+ (F_DRV out).** Measure the MD20Amp `5V` output with the driver powered and no motor connected (value UNVERIFIED). Mega 5V pin: 5 V. 3V3: 3.3 V.
11. **PWM and DIR at the driver inputs** (B+ OFF, the 3 motors of one side connected). At low `/cmd_vel`: 20 kHz PWM, 5 V swing at the MD20Amp input, clean edges. If not: fit U7. Check the direction of each side; if one side runs backwards, swap MA/MB of its motors (preferred) or flip the DIR level in `config.h`.
12. **EN-ESTOP.** Released: `EN-ESTOP` = 5 V (TP1), pin 30 LOW (TP2, under 1 V). Pressed: TP1 **below 0.8 V**, TP2 HIGH (above 4 V). If TP1 is above 0.8 V: lower R_PD (section 7).
13. **A1.** Bench supply 12.0 V at BB1: A1 = 3.00 V. At 14.6 V: 3.65 V (under 3.7 V). Firmware battery topic (`/battery_voltage`) agrees within 0.2 V once `BATTERY_DIVIDER_RATIO` matches the measured ratio.
14. **J1 and the bus.** Battery connected through J1: the arc must be small; F1 in, SW1 on: BB1 = 12.2 to 13.2 V (harness). C1 voltage the same. No heat on D1 after 1 minute (touch).
15. **K1 (if fitted).** SW2 released: coil 12 V, BB1 live. Pressed: coil 0 V, BB1 below 0.5 V, the driver `5V` and the Mega still on. Release: K1 closes, listen for a single click.
16. **One motor at a time** (harness section 8 step 8): insert F2, then F3, and so on. Current at the bench supply: no-load 0.8 A per motor (listing), do not go on above that with the wheel in the air.
17. **Stall measure (once, wheel blocked 1 s, bench limit 15 A).** Write the stall current on the card; set F2 to F7 and F1 from it.
18. **Noise check.** Motors at 0.3 m/s: scope A1 and pin 19 (RX1): no spikes above 5.5 V on A1; USB link to the Pi stays up for 5 minutes.

## 15. Open questions for the owner

1. Which `config.h` is the real rover: ANSWERED 2026-12-15: the Pi-tested one (ultrasonics on 32 to 41, MTF-02P on the Pi UART), now applied (section 11).
2. Does the Robofest 6.0 / IGVC rulebook need an E-stop that cuts power? If yes, K1 becomes ESSENTIAL (Rs 439).
3. Main fuse: 30 A (trips on a long 50 deg climb) or 40 A (matches the BMS)? Needs the measured motor current and stall current.
4. Is the BNO085 breakout 5 V tolerant on SDA/SCL? (decides if U10 is ESSENTIAL for I2C)
5. MD20Amp data: `SLP` pin and its threshold, PWM and DIR input current, the `5V` output value, the board pinout (exact page not found), and the logic GND to `B-` tie. All UNKNOWN; each is a meter or data-sheet check.
6. Charger: confirm it is CV-limited at 14.6 V (a TVS cannot survive a charger fault).
7. Inline fuse type (blade or glass) and the Pi shield model.
8. Is U9 (Rs 1000 to 2500) wanted before a bench test shows a Pi problem? (the default is no)
