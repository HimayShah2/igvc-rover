# IGVC Rover: Optimal Hardware Specs, Cost Analysis & Custom PCB Design Guide

**Project**: GUJCOST Robofest 6.0 — IGVC Autonomous Rover  
**Target Architecture**: Rocker-Bogie 6WD + 4-DOF Arm + Raspberry Pi 5 + ESP32s  
**Author**: Systems & Hardware Engineering Division  
**Date**: November 2026  

---

## 1. Battery System: Optimal Specs, Sizing & Cost

### 1.1 Chemistry Comparison: Why 4S LiFePO4 Wins
| Parameter | 4S LiFePO4 (Selected) | 3S / 4S Li-ion (NMC 18650) | Sealed Lead Acid (SLA) |
| :--- | :--- | :--- | :--- |
| **Nominal Voltage** | **12.8 V** ($4 \times 3.2\text{ V}$) | 11.1 V / 14.8 V | 12.0 V |
| **Discharge Voltage Curve** | **Virtually flat at 12.8V across 80% DoD** | Slopes continuously from 12.6V $\to$ 9.0V | Drops sharply under load |
| **Cycle Life** | **2,500 – 4,000 cycles** | 300 – 500 cycles | 200 – 300 cycles |
| **Safety / Thermal Stability** | **Zero thermal runaway risk** (safe up to 60°C in outdoor sun) | Risk of fire if punctured or overheated | Heavy, sulfuric acid hazard |
| **Usable Capacity (DoD)** | **90% – 95%** | 80% | 50% |
| **Weight for 20Ah** | **~2.4 – 2.8 kg** | ~1.6 – 1.9 kg | ~7.5 – 8.5 kg |

### 1.2 Capacity & Current Sizing Calculations
- **Drive Motors (6× RMCS-5030)**:
  - Continuous running load: $\approx 1.2\text{ A}$ per motor $\times 6 = 7.2\text{ A}$.
  - Peak torque / rough grass climb: $\approx 3.5\text{ A} \times 6 = 21.0\text{ A}$.
  - Instantaneous stall: up to $35.0\text{ A}$.
- **Manipulator Arm (5× MG996R / DS3218)**:
  - Average dynamic movement: $\approx 1.5\text{ A}$ total at 6.0V ($\approx 0.8\text{ A}$ from 12V bus).
- **Compute & Sensors**:
  - Raspberry Pi 5 (full 4-core load) + RPLiDAR C1 + Camera + 3× ESP32: $\approx 3.0\text{ A}$ at 5.0V ($\approx 1.3\text{ A}$ from 12V bus).
- **Total Continuous Draw**: $7.2 + 0.8 + 1.3 \approx \mathbf{9.3\text{ A} - 11.5\text{ A}}$ average.
- **Runtime Requirement**: $1.5\text{ to }2.0\text{ hours}$ continuous operation:
  $$\text{Required Capacity} = 11.5\text{ A} \times 1.75\text{ h} = 20.1\text{ Ah}$$

### 1.3 Recommended Battery Pack Specification
* **Chemistry**: Lithium Iron Phosphate (LiFePO4) 4S1P or 4S4P (32700 cylindrical cells or prismatic cells).
* **Nominal Voltage**: $12.8\text{ V}$ (Full charge: $14.6\text{ V}$, Cutoff: $10.0\text{ V}$).
* **Capacity**: **$20\text{ Ah}$** (256 Wh).
* **Continuous Discharge Current**: $40\text{ A}$ (2C continuous rating).
* **Peak Discharge Current**: $60\text{ A}$ (3C pulse rating for $\le 10$ seconds).
* **BMS Protection**: 4S 50A Continuous Smart BMS with:
  - Overcharge cutoff ($3.65\text{ V}$/cell).
  - Overdischarge cutoff ($2.50\text{ V}$/cell).
  - Short-circuit protection ($< 250\ \mu\text{s}$).
  - Temperature sensor cutoff ($> 65^\circ\text{C}$).
* **Output Connector**: High-current **XT60H** or **XT90-S** (with anti-spark resistor).
* **Dimensions & Weight**: $\approx 180 \times 75 \times 165\text{ mm}$, weight $\approx 2.6\text{ kg}$.
* **Charger**: 14.6V 5A CC/CV LiFePO4 Smart Charger (full recharge in ~4 hours).

### 1.4 Estimated Cost:
- **Pack**: ₹7,500 – ₹9,500 ($90 – $115 USD) *(e.g. from Robu.in, Tanotis, or local battery assemblers)*.
- **Smart Charger (14.6V 5A)**: ₹1,400 – ₹1,800 ($17 – $22 USD).

---

## 2. Motors: Optimal Specs & Costs

### 2.1 Traction Drive Motors (6× Planetary Geared DC with Optical Encoders)
* **Model**: Rhino / Robokits **RMCS-5030 / RMCS-5034** (IG32/IG42 all-metal planetary gearbox).
* **Operating Voltage**: 12V DC nominal.
* **No-Load Speed**: **60 RPM** (at 60 RPM with $0.20\text{ m}$ diameter wheels: $v = \omega r = \frac{60 \times 2\pi}{60} \times 0.10 = 0.628\text{ m/s}$, matching IGVC safe course speed).
* **Rated Torque**: **40 – 50 kgf·cm** ($3.9 – 4.9\text{ N}\cdot\text{m}$) continuous per motor.
  - Across 6 motors: Total rated torque = $\mathbf{240 - 300\text{ kgf}\cdot\text{cm}}$ ($23.5 - 29.4\text{ N}\cdot\text{m}$), effortlessly scaling 15° grassy inclines with a 40 kg payload.
* **Stall Torque**: $> 120\text{ kgf}\cdot\text{cm}$ ($11.8\text{ N}\cdot\text{m}$).
* **Current**: No-load: $0.35\text{ A}$; Rated load: $1.2\text{ A}$; Stall: $6.5\text{ A}$.
* **Encoder**: Integrated rear-shaft optical quadrature encoder with **39,524 CPR** on the output shaft.
* **Cost**: ₹2,500 – ₹2,900 each ($30 – $35 USD).
  - **Total for 6 motors**: **₹15,000 – ₹17,400 ($180 – $210 USD)**.

### 2.2 Robotic Arm & Gripper Servos (5× High-Torque Digital Servos)
* **Baseline Choice**: TowerPro **MG996R** Digital Metal Gear Servo.
  - Torque: $11.0\text{ kgf}\cdot\text{cm}$ at 6.0V.
  - Cost: ₹400 – ₹450 each ($5 USD).
* **Recommended Optimal Hybrid Setup**:
  - **Joint 1 (Waist Yaw)**: 1× MG996R ($11\text{ kgf}\cdot\text{cm}$) — purely inertial rotation.
  - **Joint 2 (Shoulder Pitch)**: 1× **DS3218 / RDS3225 (20–25 kgf·cm metal gear)** — carries the entire arm cantilever load!
  - **Joint 3 (Elbow Pitch)**: 1× **DS3218 (20 kgf·cm metal gear)** — carries forearm and payload.
  - **Joint 4 (Wrist Pitch)**: 1× MG996R ($11\text{ kgf}\cdot\text{cm}$).
  - **Gripper (Claw)**: 1× MG996R ($11\text{ kgf}\cdot\text{cm}$).
* **Operating Voltage**: **6.0 V DC regulated** (never 4.8V or 5V, as torque drops by 30% and stall current increases).
* **Cost for Hybrid Arm Set**:
  - 2× DS3218 (20kg): ₹850 × 2 = ₹1,700 ($20 USD).
  - 3× MG996R (11kg): ₹420 × 3 = ₹1,260 ($15 USD).
  - **Total for Arm Servos**: **₹2,960 ($35 USD)**.

---

## 3. Other Core Electronics & Bill of Materials (BOM)

| Item | Component / Model | Key Specs | Qty | Unit Cost (INR) | Total Cost (INR / USD) |
| :--- | :--- | :--- | :---: | :---: | :---: |
| **Compute SBC** | Raspberry Pi 5 (16GB RAM) | 4× Cortex-A76 @ 2.4GHz, 16GB LPDDR4X | 1 | ₹11,500 | ₹11,500 ($138) |
| **SBC Cooling** | RPi Official Active Cooler | Aluminum heatsink + PWM blower | 1 | ₹650 | ₹650 ($8) |
| **Microcontrollers** | ESP32-WROOM-32D (30/38 pin) | 240MHz Dual-Core, 520KB SRAM, FreeRTOS | 3 | ₹320 | ₹960 ($12) |
| **Motor Drivers** | BTS7960 43A Dual H-Bridge | 6V–27V, 43A peak, 20kHz PWM | 3 | ₹500 | ₹1,500 ($18) |
| **2D LiDAR** | Slamtec RPLiDAR C1 (DToF) | 12m range, 10Hz scan, USB-C | 1 | ₹9,500 | ₹9,500 ($115) |
| **Camera** | RPi Camera Module 3 Wide | Sony IMX708, 102° horiz FoV, CSI-2 | 1 | ₹3,100 | ₹3,100 ($37) |
| **9-DOF IMU** | BNO085 Breakout Board | Onboard Sensor Hub fusion, I2C / UART | 1 | ₹2,500 | ₹2,500 ($30) |
| **5.1V Buck Converter** | 12V $\to$ 5.1V 5A Buck (USB-C PD) | Dedicated high-efficiency step-down | 1 | ₹450 | ₹450 ($5.5) |
| **6.0V Servo Buck** | XL4016 12V $\to$ 6V 8A-10A Step-down | High current inductor + trim pot | 1 | ₹380 | ₹380 ($4.5) |
| **Emergency Stop** | Red Mushroom Twist-to-Release | 10A 250V Normally-Closed (NC) | 1 | ₹250 | ₹250 ($3) |
| **Protection & Fuses** | Maxi Blade Fuse Block + 40A Fuses | Automotive gold-plated terminals | 1 | ₹200 | ₹200 ($2.5) |
| **Wiring & Connectors** | 12/16/18 AWG Silicone + XT60s | High-flex heat-resistant silicone | Kit | ₹800 | ₹800 ($10) |
| **Custom Shield PCB** | IGVC-PDB-CARRIER-V1 (2-Layer) | 100×100mm, 2oz copper (5 boards) | 5 | ₹1,200 | ₹1,200 ($14.5) |
| **Total Electronics** | — | — | — | — | **~₹50,900 (~$610 USD)** |

---

## 4. What Custom PCB Should Be Made?

Instead of an unreliable "bird's nest" of DuPont breadboard jumper wires, loose buck converters, and unanchored microcontrollers—which invariably fail during outdoor vibration—we design a single **2-Layer Power Distribution & Carrier Shield PCB**:

### Board Name: `IGVC-PDB-CARRIER-V1`
- **Dimensions**: $100\text{ mm} \times 100\text{ mm}$ (fits within standard cheap $5 prototype brackets at JLCPCB / PCBWay).
- **Layer Count**: 2-Layer FR-4.
- **Copper Weight**: **2 oz (70 $\mu$m)** — essential to carry up to 35A traction current without thermal trace burnout.
- **Surface Finish**: HASL with lead or ENIG (Electroless Nickel Immersion Gold).

```
┌────────────────────────────────────────────────────────────────────────┐
│                        IGVC-PDB-CARRIER-V1                             │
│                                                                        │
│  [XT60 12V IN] ──► [40A FUSE] ──► [E-STOP HDR] ──► [REVERSE POLARITY]  │
│                                                                        │
│  ┌───────────────────────┐             ┌────────────────────────────┐  │
│  │ 12V TRACTION BUSBARS  │             │ 12V -> 6.0V 8A SERVO BUCK  │  │
│  │ (3x Screw Terminals)  │             │ (XL4016 Integrated Module) │  │
│  │ To 3x BTS7960 Drivers │             └─────────────┬──────────────┘  │
│  └───────────────────────┘                           │                 │
│                                            ┌─────────▼──────────────┐  │
│                                            │ 5x 3-Pin SERVO HEADERS │  │
│                                            │ [Sig | 6V | GND]       │  │
│                                            │ + 2200uF Low-ESR Cap   │  │
│                                            └────────────────────────┘  │
│  ┌──────────────────────────────────────────────────────────────────┐  │
│  │ ESP32 DUAL SOCKET CARRIER                                        │  │
│  │                                                                  │  │
│  │  ┌───────────────────────┐            ┌───────────────────────┐  │  │
│  │  │ ESP32 #1: MOTOR/ESTOP │            │ ESP32 #2: ARM/SERVO   │  │  │
│  │  │ (30-Pin Female Socket)│            │ (30-Pin Female Socket)│  │  │
│  │  └───────────┬───────────┘            └───────────┬───────────┘  │  │
│  │              │                                    │              │  │
│  │   6x Encoder RC Headers                PWM Level Buffering       │  │
│  │   (JST-XH 4-Pin: V,G,A,B)                                        │  │
│  └──────────────────────────────────────────────────────────────────┘  │
│                                                                        │
│  ┌──────────────────────┐             ┌─────────────────────────────┐  │
│  │ 12V -> 5.1V 5A BUCK  │             │ BNO085 ISOLATED I2C HEADER  │  │
│  │ (Logic & RPi 5 Rail) │             │ (4-Pin JST + 2.2k Pullups)  │  │
│  └──────────────────────┘             └─────────────────────────────┘  │
│                                                                        │
│  [ STAR GROUND STUD ] ◄── Physical single-point ground reference       │
└────────────────────────────────────────────────────────────────────────┘
```

### 4.1 Key Schematic Blocks on the Board

#### Block 1: Power Input & Surge Protection
- **Power Entry**: High-current XT60 male vertical connector.
- **Reverse Polarity Protection**: P-Channel High-Power MOSFET (e.g. `IRF4905` or `AOD4184`) with a $15\text{V}$ Zener gate protection diode, yielding $< 0.05\text{ V}$ drop (replacing high-loss diodes).
- **Main Fuse**: Automotive Maxi/Mini blade fuse socket directly on PCB (40A rating).
- **E-Stop Header**: 2-pin screw terminal for the external latching mushroom button. Breaking this loop kills power to the motor traction rail instantly while keeping 5V logic alive for logging.
- **TVS Diode**: `SMBJ15A` across 12V and GND to suppress inductive voltage spikes from motor braking.

#### Block 2: Dual DC-DC Step-Down Converters
- **Servo Power Rail (6.0V / 8A)**:
  - Footprint accommodates an onboard high-efficiency buck circuit (`XL4016` or drop-in daughterboard module).
  - Output goes directly to a dedicated servo power bus.
  - Features a massive **$2200\ \mu\text{F} / 16\text{V}$ Low-ESR electrolytic capacitor** adjacent to the servo headers to absorb inductive transients.
- **Logic & Compute Rail (5.1V / 5A)**:
  - High-efficiency synchronous buck converter (or headers for an external module e.g. `TPS5450` / `MP1584`).
  - Powers Raspberry Pi 5 via dedicated heavy traces, plus the ESP32 boards and sensors.

#### Block 3: Dual ESP32 Microcontroller Sockets
- Female 2.54mm header strips (2× 15-pin for each ESP32):
  - **Socket 1 (Motor & Localization Controller)**: Breaks out PWM outputs (GPIO 18, 19, 22, 23) to driver terminal headers, and encoder inputs (GPIO 34, 35, 36, 39) to filtered sensor headers.
  - **Socket 2 (Arm & Auxiliary Controller)**: Breaks out 5× PWM outputs (GPIO 25, 26, 27, 14, 12) directly to the servo rail.
- Allows instant replacement of any ESP32 board in 10 seconds without soldering.

#### Block 4: Encoder Input Conditioning
- 6× 4-pin JST-XH connectors for the RMCS-5030 motor encoders:
  - Pinout: `[1: VCC (3.3V/5V), 2: GND, 3: Channel A, 4: Channel B]`.
  - Onboard hardware low-pass RC filters ($100\ \Omega$ series resistor + $1\ \text{nF}$ capacitor) on every channel to strip high-frequency motor brush noise before it reaches the ESP32 GPIOs.
  - 10k $\Omega$ pull-up resistors to ensure crisp digital square-wave transitions.

#### Block 5: Driver Interface Terminal Blocks
- 3× 6-pin screw terminals / headers for the 3× BTS7960 motor driver modules:
  - `[RPWM, LPWM, R_EN, L_EN, VCC, GND]`.
  - R_EN and L_EN tied to 3.3V through 1k pull-ups with jumper override.

#### Block 6: Ground Plane & EMI Strategy
- **Split-Plane Star Grounding**:
  - Top layer: High-current traction copper pour connecting Battery Negative to BTS7960 grounds.
  - Bottom layer: Sensitive logic ground plane connecting ESP32, IMU, and RPi grounds.
  - The two planes touch at **exactly one single point** (Star Ground Net-Tie) directly at the battery negative terminal pad. This guarantees that high motor return currents never flow through logic grounds!

---

## 5. Summary of Total System Investment

| Category | Optimal Component Selection | Total Estimated Cost (INR) | Total Estimated Cost (USD) |
| :--- | :--- | :---: | :---: |
| **Battery Subsystem** | 12.8V 20Ah LiFePO4 + 50A BMS + 5A Smart Charger | ₹9,500 | $115 |
| **Drive Motors** | 6× RMCS-5030 12V 60RPM with 39,524 CPR Encoders | ₹16,200 | $195 |
| **Arm Servos** | Hybrid: 2× DS3218 (20kg) + 3× MG996R (11kg) | ₹2,960 | $35 |
| **Electronics & Drivers** | 3× BTS7960, 3× ESP32, Active Buck Converters | ₹3,290 | $40 |
| **Sensors & Vision** | RPLiDAR C1 (12m DToF) + RPi Cam 3 Wide + BNO085 IMU | ₹15,100 | $182 |
| **Compute Engine** | Raspberry Pi 5 16GB RAM + Official Active Cooler | ₹12,150 | $146 |
| **Custom Carrier PCB** | 5× 2-layer 2oz copper boards + SMD/TH components | ₹2,500 | $30 |
| **Harnessing & E-Stop** | XT60s, 12 AWG silicone, Emergency button, Fuses | ₹1,250 | $15 |
| **TOTAL HARDWARE INVESTMENT** | **Turn-key Complete Autonomous IGVC Rover** | **~₹62,950** | **~$758 USD** |

This configuration achieves the highest possible reliability-to-cost ratio for Robofest 6.0, strictly conforming to the 100% passing software stack and eliminating physical failure modes before field deployment.
