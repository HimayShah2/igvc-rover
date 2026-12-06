> **ARCHIVED (2026-12-06). Do not wire from this file.** It is the old ESP32 design (ESP32 GPIO pins, 6x RMCS-5030 with encoders, MG996R servos, 40 A fuse, 20 Ah). The current wiring is `docs/bringup/WIRING_HARNESS.md` and `firmware/mega_controller/include/config.h`.

# Complete Electrical Wiring & Power Distribution Guide
> **GUJCOST Robofest 6.0 IGVC Rover — Traction, Logic & Signal Harnessing**
> Built for High Electrical Isolation, Noise Immunity, and Safe Outdoor Operation.

---

## 1. Power Distribution Topology

```
                  [ 12.8V 20Ah 4S LiFePO4 Battery ]
                                 │
                     [ 40A Master Inline Fuse ]
                                 │
                   [ Emergency Stop Pushbutton ]
                                 │
            ┌────────────────────┴────────────────────┐
            │                                         │
   (12 AWG Silicone)                         (16 AWG Silicone)
   [ Traction 12V Rail ]                     [ Auxiliary Rail ]
            │                                         │
  ┌─────────┴─────────┐                     ┌─────────┴─────────┐
  │ 3x Dual BTS7960   │                     │ 12V -> 5.1V Buck  │ (10A Step-down)
  │ Motor Drivers     │                     │ (Logic Power)     │
  └─────────┬─────────┘                     └─────────┬─────────┘
            │                                         │
     6x RMCS-5030 Motors               ┌──────────────┴──────────────┐
     (Left/Right 6WD)                  │                             │
                                  Raspberry Pi 5            LiDAR + ESP32s
                                  (USB-PD Port)             (Clean 5V Rail)

                                            │
                                    (18 AWG Silicone)
                                    [ 12V -> 6.0V Buck ] (5A Step-down)
                                            │
                                  5x MG996R Servos (Arm)
```

---

## 2. Wire Gauges & Overcurrent Protection

| Circuit Segment | Nominal Voltage | Peak Current | Recommended Wire | Protection / Fuse |
| :--- | :--- | :--- | :--- | :--- |
| **Battery $\to$ Main Bus** | 12.8V DC | 35.0 A | **10–12 AWG Flexible Silicone** | 40A Maxi Blade Fuse |
| **Main Bus $\to$ BTS7960 Drivers** | 12.8V DC | 12.0 A / module | **12–14 AWG Flexible Silicone** | 15A Mini Blade Fuse per driver |
| **BTS7960 $\to$ RMCS-5030 Motors** | 12.8V DC | 4.0 A / motor | **16 AWG Stranded Wire** | Internal driver thermal shutdown |
| **Main Bus $\to$ 5.1V Step-Down** | 12.8V DC | 4.5 A | **16 AWG Flexible Silicone** | 7.5A Mini Blade Fuse |
| **5.1V Buck $\to$ Raspberry Pi 5**| 5.1V DC | 5.0 A | **18 AWG Stranded Wire** | Polyswitch PTC self-resetting |
| **Main Bus $\to$ 6.0V Servo Buck**| 12.8V DC | 3.5 A | **18 AWG Flexible Silicone** | 5A Mini Blade Fuse |
| **6.0V Buck $\to$ Arm Servos Rail**| 6.0V DC | 4.5 A | **18 AWG Stranded Wire** | Direct fused bus |
| **Signal / Encoder Lines** | 3.3V / 5.0V | < 20 mA | **24–26 AWG Shielded Ribbon** | Logic level isolation |

---

## 3. Microcontroller Pin-to-Component Connections

### 3.1 ESP32 Motor Controller Board

```
               ┌─────────────────────────────────────┐
               │         ESP32-WROOM-32D Core        │
               └─────────────────────────────────────┘
                 │ (GPIO 18) ────────> Left BTS7960 RPWM (20 kHz PWM)
                 │ (GPIO 19) ────────> Left BTS7960 LPWM (Direction)
                 │ (GPIO 22) ────────> Right BTS7960 RPWM (20 kHz PWM)
                 │ (GPIO 23) ────────> Right BTS7960 LPWM (Direction)
                 │
                 │ (GPIO 35) <──────── Left Encoder Channel A (ISR)
                 │ (GPIO 36) <──────── Left Encoder Channel B (ISR)
                 │ (GPIO 39) <──────── Right Encoder Channel A (ISR)
                 │ (GPIO 32) <──────── Right Encoder Channel B (ISR)
                 │
                 │ (GPIO 25) ────────> Joint 1 Base Servo (50 Hz PWM)
                 │ (GPIO 26) ────────> Joint 2 Shoulder Servo (50 Hz PWM)
                 │ (GPIO 27) ────────> Joint 3 Elbow Servo (50 Hz PWM)
                 │ (GPIO 14) ────────> Joint 4 Wrist Servo (50 Hz PWM)
                 │ (GPIO 12) ────────> Gripper Servo (50 Hz PWM)
                 │
                 │ (GPIO 34) <──────── Physical E-Stop Button (Active-Low)
                 │
                 │ (GND)     ────────> Common Star Ground
```

### 3.2 BNO085 IMU Bridge Connection

```
        ESP32 IMU Bridge                  BNO085 Breakout Board
     ┌────────────────────┐               ┌────────────────────┐
     │           GPIO 21  ├───────────────┤ SDA (2.2k Pullup)  │
     │           GPIO 22  ├───────────────┤ SCL (2.2k Pullup)  │
     │           3V3      ├───────────────┤ VCC (3.3V Reg)     │
     │           GND      ├───────────────┤ GND                │
     └────────────────────┘               └────────────────────┘
```

---

## 4. Grounding & EMI Elimination Rules

1. **Star-Ground Topology**: Connect the traction ground (motor drivers) and logic ground (Raspberry Pi, ESP32s, sensors) at a single physical brass grounding stud near the battery negative terminal. Never daisy-chain high-current motor grounds through logic boards.
2. **Motor Flyback Noise Suppression**: Solder a $0.1\,\mu\text{F}$ ceramic capacitor across motor terminal pairs (+ and -) and from each terminal to the metal motor casing to suppress brush commutation noise.
3. **Twisted Pairs**: Twist motor power leads ($12\text{V} / \text{GND}$) together (3–4 twists per inch) to cancel radiated magnetic fields. Keep encoder and I2C signal wires physically separated by at least 5 cm from traction cables.
