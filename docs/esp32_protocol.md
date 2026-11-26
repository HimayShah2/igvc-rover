# ESP32 Binary Serial Protocol Specification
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
