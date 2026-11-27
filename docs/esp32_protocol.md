# ESP32 / Arduino Mega Binary Serial Protocol Specification
> **GUJCOST Robofest 6.0 IGVC Rover — Deterministic Hard Real-Time UART Protocol**
> Designed for Raspberry Pi 5 $\leftrightarrow$ ESP32 microcontrollers over USB-Serial (115200 baud, 8N1).

---

## 1. Frame Structure

Every UART frame begins with a start sentinel and ends with a single-byte XOR checksum:

```
+------------+------------+-----------+----------------------+----------------+
| START BYTE | MESSAGE ID |  LENGTH   |   PAYLOAD DATA       |  XOR CHECKSUM  |
|   (0xAA)   |  (MSG_ID)  |   (LEN)   |   (LEN Bytes)        |     (1 Byte)   |
|   1 Byte   |   1 Byte   |  1 Byte   | Little-Endian Binary |     1 Byte     |
+------------+------------+-----------+----------------------+----------------+
```

### Checksum Algorithm
The checksum is an iterative XOR of the message ID, length, and all payload bytes:
$$\text{CHECKSUM} = \text{MSG\_ID} \oplus \text{LEN} \oplus \bigoplus_{i=0}^{\text{LEN}-1} \text{PAYLOAD}[i]$$

---

## 2. Packet Dictionary (Matches Firmware & `serial_bridge_node.py`)

### 2.1 `0x01`: EncoderState (Motor ESP32 $\to$ RPi 5 @ 50 Hz)
Emits continuous wheel encoder tick increments, sequence counter, and hardware E-stop state.

* **Payload Length**: 29 Bytes (`<6iIB`)
* **Binary Layout**:
  ```c
  struct __attribute__((packed)) EncoderStatePacket {
      int32_t  tick_delta[6]; // Wheel tick deltas: LF, LM, LR, RF, RM, RR
      uint32_t sequence;      // Incrementing packet counter
      uint8_t  estop_active;  // 1 = Hardware E-stop triggered, 0 = Normal
  };
  ```

### 2.2 `0x02`: ArmFeedback (Arm ESP32 $\to$ RPi 5 @ 10 Hz)
Emits current angular positions of the 4 arm joints (radians), gripper state, and measured gripper current.

* **Payload Length**: 21 Bytes (`<4fBf`)
* **Binary Layout**:
  ```c
  struct __attribute__((packed)) ArmFeedbackPacket {
      float   joint_angles[4]; // Joint 1 to 4 angles in radians (IEEE-754 float32)
      uint8_t gripper_state;   // 0 = Open, 1 = Closed / Gripping
      float   current_amps;    // Gripper motor current in Amps (IEEE-754 float32)
  };
  ```

### 2.3 `0x10`: CmdVel Motion Target (RPi 5 $\to$ Motor ESP32 @ 10–20 Hz)
Dispatches commanded forward linear and angular velocity to the PID motor controller.

* **Payload Length**: 8 Bytes (`<2f`)
* **Binary Layout**:
  ```c
  struct __attribute__((packed)) CmdVelPacket {
      float linear_velocity_m_s;    // Linear speed in m/s (IEEE-754 float32)
      float angular_velocity_rad_s; // Rotational rate in rad/s (IEEE-754 float32)
  };
  ```

### 2.4 `0x11`: ArmCommand Target (RPi 5 $\to$ Arm ESP32 Event-Triggered)
Dispatches target joint angles (radians) and gripper state to the manipulator servos.

* **Payload Length**: 17 Bytes (`<4fB`)
* **Binary Layout**:
  ```c
  struct __attribute__((packed)) ArmCommandPacket {
      float   target_joints[4]; // Target angles in radians (IEEE-754 float32)
      uint8_t target_gripper;   // 0 = Full Open, 1 = Full Close
  };
  ```

### 2.5 `0x20`: IMUData (IMU Bridge ESP32 $\to$ RPi 5 @ 100 Hz)
Streams fused orientation quaternions, gyroscope rates, and linear accelerations from the BNO085 sensor hub.
By default (`IMU_USE_GAME_ROTATION_VECTOR=1`), the firmware enables **Game Rotation Vector** (gyro + accelerometer only, no magnetometer) to avoid magnetic interference from the 6 drive motors and steel frame; heading drifts ~0.5 deg/min.

* **Payload Length**: 40 Bytes (`<10f`)
* **Binary Layout**:
  ```c
  struct __attribute__((packed)) IMUDataPacket {
      float q_w, q_x, q_y, q_z; // Orientation quaternion
      float gyro_x, gyro_y, gyro_z; // Angular velocity (rad/s)
      float accel_x, accel_y, accel_z; // Linear acceleration (m/s^2)
  };
  ```

---

## 3. Heartbeat Watchdog & Failsafe Rules

1. **500 ms Watchdog Timer**:
   Both the Motor ESP32 (`0x10` `/cmd_vel`) and Arm ESP32 (`0x11` `/arm_cmd`) enforce a 500 ms command watchdog.
   * If no valid motion packet arrives within **500 milliseconds**, the Motor ESP32 automatically drives all motor PWM outputs to 0% duty cycle (neutral electronic brake).
2. **Active-Low Hardware E-Stop**:
   The physical Emergency Stop button on the rover exterior is wired normally-closed to `GPIO 39` (`ESTOP_PIN`, input-only, external pull-up).
   * When pressed, the line drops LOW, causing the Motor ESP32 to zero all motor PWM outputs and broadcast `estop_active = 1`.


---

## 4. Arduino Mega single-link mode (replaces both ESP32 boards; decision 2026-11-27)

One Arduino Mega 2560 now provides everything the ESP32 boards did (motor PWM, arm servos, BNO085 IMU, battery voltage). The Pi sees ONE USB-Serial port (`/dev/ttyMEGA`, udev alias in `tools/99-igvc-rover.rules` and `tools/bringup/99-igvc-rover.rules`), and every frame type travels over it in both directions. `serial_bridge_node` runs with `single_port:=true` (`port:=/dev/ttyMEGA`); the three-port mode is kept for the retired boards. Same 0xAA frame, same XOR checksum, same 115200 8N1.

| Direction | MSG_ID | Frame | Rate | Payload bytes | Bytes on the wire |
|---|---|---|---|---|---|
| Mega -> Pi | `0x01` | EncoderState (no encoders: ticks 0; `seq` and the E-stop byte are the point) | 50 Hz | 29 | 33 |
| Mega -> Pi | `0x02` | ArmFeedback | 10 Hz | 21 | 25 |
| Mega -> Pi | `0x20` | IMUData (BNO085) | 100 Hz | 40 | 44 |
| Mega -> Pi | `0x03` | BatteryVoltage (new) | 5 Hz | 4 | 8 |
| Pi -> Mega | `0x10` | CmdVel | 10-20 Hz | 8 | 12 |
| Pi -> Mega | `0x11` | ArmCommand | event | 17 | 21 |

### 4.1 `0x03`: BatteryVoltage (Mega -> Pi @ 5 Hz)
* **Payload Length**: 4 Bytes (`<f`): battery voltage in volts (IEEE-754 float32), measured by a resistor divider into one Mega analog pin (10-bit ADC, 5 V reference). The divider ratio and the pin are hardware constants, to be set when the board is wired. Published by the bridge on `/battery_voltage` (`std_msgs/Float32`); the encoder-less speed estimate uses it to scale the motor model.

### 4.2 Link budget
Mega -> Pi: 50 x 33 + 10 x 25 + 100 x 44 + 5 x 8 = 6,340 B/s against 11,520 B/s available at 115200 8N1 (55 %). Pi -> Mega: about 20 x 12 + a few arm commands = about 300 B/s. The two directions do not compete (full duplex). If the IMU rate is raised, move the link to 230400 baud on both ends.

### 4.3 Receive rules (verified by `tests/test_serial_bridge_single_port.py`)
The bridge drops, without publishing and without losing the next good frame: bytes before a start byte, a frame with a bad checksum, an unknown MSG_ID, a known MSG_ID with the wrong length, and it reassembles a frame split across reads.

### 4.4 Safety on the Mega (implemented in `firmware/mega_controller`, compiles; behaviour NOT verified on a board)
* 500 ms watchdog on `0x10`: no valid frame in 500 ms drives every motor PWM to 0.
* Hardware E-stop input (normally closed, active-low with pull-up on a digital pin): pressed -> all PWM 0 and `estop_active = 1` in `0x01`.
* The Mega has 8 KB SRAM and 5 V logic; see CLAUDE.md section 1 for the constraints (timer PWM at 20 kHz, Servo library timer, BNO085 logic level and library size).

### 4.5 Firmware and tests
`firmware/mega_controller` (PlatformIO, `megaatmega2560`) implements this section. Its frame layer (`include/protocol.h`) is tested against the Python bridge on the host by `tests/test_mega_firmware_protocol.py`. Timing, PWM, watchdog, E-stop, servos and the BNO085 are bench items (see the firmware README).
