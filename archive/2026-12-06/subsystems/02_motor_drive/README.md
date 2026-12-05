# Subsystem 02: 6WD Motor Drive & Kinematics Bringup

## 1. Subsystem Scope
This stage brings up and calibrates the 6-wheel rocker-bogie skid-steer drive system in total isolation from perception and navigation. It verifies:
- 3× BTS7960 Dual H-Bridge motor drivers (20 kHz timer PWM from the Arduino Mega).
- 6× RMCS-5030 planetary geared DC motors (12V, 60 RPM, 39,524 CPR encoders).
- Skid-steer kinematics: $v_L = v - \frac{\omega W}{2}, \quad v_R = v + \frac{\omega W}{2}$.
- 500ms heartbeat watchdog failsafe.

---

## 2. Hardware Wiring Checklist
Pin map source: `firmware/mega_controller/include/config.h` (it wins if this table differs). No wheel encoders are fitted.

| Mega Pin | Function | BTS7960 Pin / Sensor | Notes |
| :--- | :--- | :--- | :--- |
| **D5** | Left PWM Forward (RPWM) | Left drivers RPWM | Timer3 OC3A, 20 kHz |
| **D2** | Left PWM Reverse (LPWM) | Left drivers LPWM | Timer3 OC3B, 20 kHz |
| **D6** | Right PWM Forward (RPWM)| Right drivers RPWM | Timer4 OC4A, 20 kHz |
| **D7** | Right PWM Reverse (LPWM)| Right drivers LPWM | Timer4 OC4B, 20 kHz |
| **D30** | E-Stop Hardware Pin | Normally-closed switch to GND | Internal pull-up; open circuit = E-stop latched |

> [!CAUTION]
> Put the rover on a mechanical test bench with wheels elevated off the ground before executing any motor commands.

---

## 3. How to Bring Up Motors in Isolation

### Step 1: Launch the Dedicated Serial Bridge
Launch **only** the motor bridge node:
```bash
ros2 launch subsystems/02_motor_drive/bringup_motors.launch.py
```
This starts `serial_bridge_node` on the Mega link `/dev/ttyMEGA` (argument `port:=`), listening on `/cmd_vel` and publishing `/encoder_state` (E-stop + seq, no ticks) at 50 Hz.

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
Validates that sending `/cmd_vel` followed by a 600ms silence causes the Mega to drop all motor PWM to 0.

---

## 4. Pass / Fail Criteria
- **Pass**:
  - Rotating wheels forward increases encoder tick count monotonically.
  - Zero motor movement occurs when E-Stop switch is pressed.
  - Motor stops immediately upon terminal interruption (`Ctrl+C`).
- **Fail**:
  - Encoder ticks decrease when wheel spins forward: Invert encoder channel A and B wiring.
  - Wheel spins in reverse when commanded forward: Swap RPWM and LPWM control lines.
