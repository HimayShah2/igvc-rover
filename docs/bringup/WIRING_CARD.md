# Wiring card: 6 BTS7960 modules (print on one page)

Full text and the reasons: [WIRING_HARNESS.md](WIRING_HARNESS.md). Colours are **ASSUMED**. Left = +y, front = +x. Power OFF and fuses OUT until the procedure says so. Wheel runs backwards: swap that module `M+` / `M-`. NEVER swap the PWM wires.

| Module | Side / place | Wheel | Mega pins (RPWM / LPWM) | H lead | P lead (10 A) | M lead |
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
| `R_EN`, `L_EN`, `VCC` | orange | net `5V-LOG` (logic buck, NOT the Mega 5V pin) |
| `R_IS`, `L_IS` | none | open |
| `GND` | black | Mega GND |
| `B+` | red | drive rail, through the 10 A fuse |
| `B-` | black | star ground stud |
| `M+`, `M-` | red, black | motor (swap if the wheel is backwards) |

| Lead | Wires | Connector | Gauge |
|---|---|---|---|
| H-L, H-R | green, blue, black, orange (4 wires, splits to 3 modules) | Dupont, WAGO 221 | ND |
| P-L1 to P-R3 | red + black twin | XT60 pair, ring terminals, ferrules | 14 AWG |
| M-L1 to M-R3 | red + black, twisted, 0.1 uF at the motor | ferrules (motor end ND) | 14 AWG |

| Fuse / limit | Value |
|---|---|
| Per module | 10 A (owner). Motor 7.5 A max load, stall NOT stated |
| Main | 30 A first choice, size OPEN. 6 x 7.5 A = 45 A > 36 A (3C) |
| Logic buck input | 2 A (**ASSUMED**) |
| Logic buck output | 5.0 V (**ASSUMED**), set and meter before connecting |
| Pack | 12.8 V nominal, 14.6 V full |

Pi 5: own 4-cell battery shield. Model: ____________  Shield checked 5.1 V at load: ____ V.
Ground: Pi 0 V -> USB -> Mega GND -> module GND -> `B-` -> star stud. NO second ground wire between the two batteries.

| Step | Check | Result |
|---|---|---|
| 1 | Labels on both ends of all leads; modules marked L1 to R3 | |
| 2 | Battery + to star stud: open. Drive rail to star: open | |
| 3 | Each `B+` to its fuse holder, each `B-` to the stud, `B+` to `B-` open | |
| 4 | Green / blue / black of H-L and H-R reach 3 modules and the right Mega pin / GND; no shorts | |
| 5 | Orange reaches 6 x `VCC`, `R_EN`, `L_EN` and the logic buck; orange to Mega 5V: open | |
| 6 | Pin 30 to GND closed (E-stop released), open when pressed | |
| 7 | Logic buck 5.0 V measured. Logic current: ______ mA | |
| 8 | PWM at module header, 3 modules on one pin: 20 kHz, clean (fan-out check) | |
| 9 | Drive rail 12.2 to 13.2 V | |
| 10 | One module at a time (fuse in): wheel turns forward. L1 L2 L3 R1 R2 R3 | |
| 11 | Per-side tests: both fwd, both back, right only, left only, spin left | |
| 12 | E-stop stops all wheels at once; latched; Pi and Mega stay on; 500 ms watchdog | |

Teleop test commands (10 Hz, wheels in the air): forward `{linear: {x: 0.1}}`, backward `{linear: {x: -0.1}}`, right only `{linear: {x: 0.1}, angular: {z: 0.306}}`, left only `{linear: {x: 0.1}, angular: {z: -0.306}}`.

Signed: ____________  Date: ____________
