# Subsystem 03: BNO085 9-DOF IMU Bringup

## 1. Subsystem Scope
In the IGVC Rover rocker-bogie skid-steer architecture, **the IMU is the sole authority on heading ($\theta$)**. Wheel encoders slip and scrub laterally, meaning wheel odometry cannot be trusted for yaw. This bringup stage validates:
- BNO085 9-DOF sensor communication over I2C (`0x4A` or `0x4B`) or through the Arduino Mega (`/dev/ttyMEGA`, frame `0x20`).
- Sensor Hub onboard fusion outputting stable quaternions at 100 Hz.
- REP 103 / REP 105 coordinate compliance ($X$ forward, $Y$ left, $Z$ up).
- Stationary drift measurement ($< 0.5^\circ$/min) and vibration damping.

---

## 2. Hardware Wiring & Vibration Damping
| Pin on BNO085 | Connection Target | Function |
| :--- | :--- | :--- |
| **VCC** | 3.3V (Clean LDO rail) | Logic Power Supply |
| **GND** | Clean Signal Ground | Common Ground |
| **SCL** | Mega pin 21 (SCL) / RPi Pin 5 | I2C Clock (requires 2.2k–4.7k pull-up to 3.3V) |
| **SDA** | Mega pin 20 (SDA) / RPi Pin 3 | I2C Data (requires 2.2k–4.7k pull-up to 3.3V) |
| **DI0 / RST** | not wired on the Mega (re-init over I2C) / RPi Pin 11 | Active-low Hardware Reset |
| **INT** | not wired on the Mega (polled) / RPi Pin 13 | Active-low Data Ready Interrupt |

> [!IMPORTANT]
> **Vibration Isolation**: Mount the BNO085 breakout board on a dedicated 3D-printed mounting plate with silicone / sorbothane isolation grommets at the geometric center of rotation of the chassis. Do not hard-bolt the IMU PCB to the aluminum chassis frame!

---

## 3. How to Bring Up the IMU in Isolation

### Step 1: Launch the IMU Driver
Run the isolated IMU bringup launch file:
```bash
ros2 launch subsystems/03_imu_bno085/bringup_imu.launch.py
```
This launches the driver publishing standard `sensor_msgs/msg/Imu` on `/imu/data` at 100 Hz.

### Step 2: Validate Stream, Quaternion Norm & Drift
In a second terminal:
```bash
python3 subsystems/03_imu_bno085/test_imu_stream.py
```
This utility will:
1. Sample `/imu/data` for 10 seconds.
2. Confirm the publication rate is $100 \pm 10$ Hz.
3. Verify quaternion normalization: $|q_w^2 + q_x^2 + q_y^2 + q_z^2 - 1.0| < 0.005$.
4. Convert quaternions to Euler degrees: Roll, Pitch, Yaw.
5. Compute stationary yaw drift rate over 30 seconds.

---

## 4. Pass / Fail Criteria
- **Pass**:
  - Publication frequency $\ge 90$ Hz.
  - Stationary yaw drift $< 0.5^\circ$/minute.
  - Rotating rover $90^\circ$ counter-clockwise increases Yaw by $+90^\circ \pm 3^\circ$.
- **Fail**:
  - Yaw drifts $> 5^\circ$/minute: IMU requires figure-8 field calibration or motor vibration is bleeding through.
  - `i2c_bus_error`: Check pull-up resistors on SDA/SCL lines.
