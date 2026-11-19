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

## 2. Packet Dictionary

### 2.1 `0x01`: EncoderState (ESP32 $\to$ RPi 5 @ 50 Hz)
Emits continuous wheel encoder tick increments and hardware E-stop state.

* **Payload Length**: 18 Bytes
* **Binary Layout**:
  ```c
  struct __attribute__((packed)) EncoderStatePacket {
      int16_t tick_delta[6]; // Wheel tick deltas: LF, LM, LR, RF, RM, RR
      uint32_t sequence;     // Incrementing packet counter
      uint8_t  estop_active; // 1 = Hardware E-stop triggered, 0 = Normal
      uint8_t  padding;      // Reserved byte for 32-bit boundary alignment
  };
  ```

### 2.2 `0x02`: ArmFeedback (ESP32 $\to$ RPi 5 @ 10 Hz)
Emits current angular positions of the 4 arm joints and measured gripper motor current.

* **Payload Length**: 10 Bytes
* **Binary Layout**:
  ```c
  struct __attribute__((packed)) ArmFeedbackPacket {
      int16_t joint_angles[4]; // Joint 1 to 4 angles in milliradians (mrad)
      uint8_t gripper_state;   // 0 = Open, 1 = Closed / Gripping
      uint8_t current_sense;   // Gripper motor ADC current reading (stall sense)
  };
  ```

### 2.3 `0x10`: CmdVel Motion Target (RPi 5 $\to$ ESP32 @ 20 Hz)
Dispatches commanded forward linear and angular velocity to the PID motor controller.

* **Payload Length**: 4 Bytes
* **Binary Layout**:
  ```c
  struct __attribute__((packed)) CmdVelPacket {
      int16_t linear_velocity_mm_s; // Linear speed in mm/s (e.g. 800 = 0.8 m/s)
      int16_t angular_velocity_mrad_s; // Rotational rate in mrad/s (e.g. 500 = 0.5 rad/s)
  };
  ```

### 2.4 `0x11`: ArmCommand Target (RPi 5 $\to$ ESP32 Event-Triggered)
Dispatches target joint angles and gripper state to the manipulator servos.

* **Payload Length**: 9 Bytes
* **Binary Layout**:
  ```c
  struct __attribute__((packed)) ArmCommandPacket {
      int16_t target_joints[4]; // Target angles in milliradians (mrad)
      uint8_t target_gripper;   // 0 = Full Open, 1 = Full Close
  };
  ```

### 2.5 `0x20`: IMUData (ESP32 $\to$ RPi 5 @ 100 Hz)
Streams fused orientation quaternions and raw gyroscope rates from the Hillcrest BNO085 sensor hub.

* **Payload Length**: 16 Bytes
* **Binary Layout**:
  ```c
  struct __attribute__((packed)) IMUDataPacket {
      int16_t q_w;       // Quaternion W * 10000
      int16_t q_x;       // Quaternion X * 10000
      int16_t q_y;       // Quaternion Y * 10000
      int16_t q_z;       // Quaternion Z * 10000
      int16_t gyro_x;    // Roll rate in mrad/s
      int16_t gyro_y;    // Pitch rate in mrad/s
      int16_t gyro_z;    // Yaw rate in mrad/s
      uint16_t sequence; // Packet counter
  };
  ```

---

## 3. Heartbeat Watchdog & Failsafe Rules

1. **500 ms Watchdog Timer**:
   The ESP32 firmware continuously increments a watchdog timer counter. Each valid `0x10` (`/cmd_vel`) packet resets this timer to zero.
   * If no valid motion packet arrives within **500 milliseconds**, the ESP32 automatically drives all 6 motor PWM outputs to 0% duty cycle (neutral electronic brake).
2. **Active-Low Hardware E-Stop**:
   The physical Emergency Stop button on the rover exterior is wired normally-closed to `GPIO 34`.
   * When pressed, the line opens, triggering an immediate hardware interrupt that pulls all BTS7960 enable pins LOW, physically disconnecting traction power.
