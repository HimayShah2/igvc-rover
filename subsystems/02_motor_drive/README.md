# Subsystem 02: 6WD Motor Drive & Kinematics Bringup

## 1. Subsystem Scope
This stage brings up and calibrates the 6-wheel rocker-bogie skid-steer drive system in total isolation from perception and navigation. It verifies:
- 3× BTS7960 Dual H-Bridge motor drivers (20 kHz PWM via ESP32 LEDC).
- 6× RMCS-5030 planetary geared DC motors (12V, 60 RPM, 39,524 CPR encoders).
- Skid-steer kinematics: $v_L = v - \frac{\omega W}{2}, \quad v_R = v + \frac{\omega W}{2}$.
- 500ms heartbeat watchdog failsafe.

---

## 2. Hardware Wiring Checklist
| ESP32 Pin | Function | BTS7960 Pin / Sensor | Notes |
| :--- | :--- | :--- | :--- |
| **GPIO18** | Left PWM Forward (RPWM) | Driver 1, 2, 3 RPWM | 20 kHz LEDC PWM channel |
| **GPIO19** | Left PWM Reverse (LPWM) | Driver 1, 2, 3 LPWM | 20 kHz LEDC PWM channel |
| **GPIO22** | Right PWM Forward (RPWM)| Driver 1, 2, 3 RPWM | 20 kHz LEDC PWM channel |
| **GPIO23** | Right PWM Reverse (LPWM)| Driver 1, 2, 3 LPWM | 20 kHz LEDC PWM channel |
| **GPIO34** | Left Motor Encoder A | RMCS-5030 Encoder A | **INPUT-ONLY (no internal pull-up)** |
| **GPIO35** | Left Motor Encoder B | RMCS-5030 Encoder B | **INPUT-ONLY (no internal pull-up)** |
| **GPIO36** | Right Motor Encoder A | RMCS-5030 Encoder A | **INPUT-ONLY (no internal pull-up)** |
| **GPIO39** | Right Motor Encoder B | RMCS-5030 Encoder B | **INPUT-ONLY (no internal pull-up)** |
| **GPIO21** | E-Stop Hardware Pin | Normally-Closed switch | Low = Emergency Stop Triggered |

> [!CAUTION]
> Put the rover on a mechanical test bench with wheels elevated off the ground before executing any motor commands.

---

## 3. How to Bring Up Motors in Isolation

### Step 1: Launch the Dedicated Serial Bridge
Launch **only** the motor bridge node:
```bash
ros2 launch subsystems/02_motor_drive/bringup_motors.launch.py
```
This starts `serial_bridge_node` communicating over `/dev/esp32_motors` (or fallback `/dev/ttyUSB0`) listening on `/cmd_vel` and publishing `/encoder_state` at 50 Hz.

### Step 2: Interactive Individual Wheel & Direction Test
In a second terminal:
```bash
python3 subsystems/02_motor_drive/test_wheel_spin.py
```
This tests:
1. Left side forward spin: Verifies positive tick count on Left Encoders.
2. Right side forward spin: Verifies positive tick count on Right Encoders.
3. Forward translation: Both sides forward.
4. Pivot in place: Left reverse, Right forward.

### Step 3: Failsafe Watchdog Verification
```bash
python3 subsystems/02_motor_drive/test_estop_watchdog.py
```
Validates that sending `/cmd_vel` followed by a 600ms silence causes the ESP32 to drop all motor PWM to 0.

---

## 4. Pass / Fail Criteria
- **Pass**:
  - Rotating wheels forward increases encoder tick count monotonically.
  - Zero motor movement occurs when E-Stop switch is pressed.
  - Motor stops immediately upon terminal interruption (`Ctrl+C`).
- **Fail**:
  - Encoder ticks decrease when wheel spins forward: Invert encoder channel A and B wiring.
  - Wheel spins in reverse when commanded forward: Swap RPWM and LPWM control lines.
