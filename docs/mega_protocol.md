# Arduino Mega Binary Serial Protocol Specification
> **GUJCOST Robofest 6.0 IGVC Rover — Deterministic Hard Real-Time UART Protocol**
> Raspberry Pi 5 $\leftrightarrow$ one Arduino Mega 2560 over one USB-Serial link (`/dev/ttyMEGA`, 115200 baud, 8N1).
> The retired ESP32 boards and their protocol notes are in `archive/esp32/` (2026-12-04).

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

### 2.1 `0x01`: EncoderState (Mega $\to$ RPi 5 @ 50 Hz)
Frame name kept from the ESP32 era. The rover has NO wheel encoders: the Mega sends the six tick fields as 0. Only `sequence` and `estop_active` carry information. (The frame stays so the bridge and `/encoder_state` keep their layout.)

* **Payload Length**: 29 Bytes (`<6iIB`)
* **Binary Layout**:
  ```c
  struct __attribute__((packed)) EncoderStatePacket {
      int32_t  tick_delta[6]; // Always 0 (no wheel encoders); the layout order is LF, LM, LR, RF, RM, RR
      uint32_t sequence;      // Incrementing packet counter
      uint8_t  estop_active;  // 1 = Hardware E-stop triggered, 0 = Normal
  };
  ```
* **E-stop byte use (2026-12-08).** `estop_active` is 1 when the hardware pin 30 is open OR a software latch (frame `0x12 = 1`) is held. `serial_bridge_node` publishes `/estop` True on the rising edge and again every 0.5 s while it stays 1. It publishes False only when the byte is 0 and no software True is in force. `local_planner_node` and `task_state_machine_node` pause on `/estop` True (see `docs/bringup/BRINGUP_GUIDE.md` section 5.4). Tested with a pseudo-terminal (`tests/test_estop_hardware.py`), never on a wired board. `/encoder_state` itself is still read only by the dashboard.

### 2.2 `0x02`: ArmFeedback (Mega $\to$ RPi 5 @ 20 Hz, v2 since 2026-12-23)
The joint angles are the Mega's **position ESTIMATE**: the state of its rate-limited ramp between the commanded waypoints (the servos
have no feedback; owner decision 2026-12-23: the ramp and the estimate run on the Mega only). The estimate is right only while the
ramp rate (`arm_ramp_rad_s`, `robot_geometry.yaml`) is below the loaded servo speed (owner measurement). Before v2 the frame echoed
the slewed command at 10 Hz and the gripper state jumped with the command.

* **Payload Length**: 34 Bytes (`<4fBfHHHBBBI`). The first 21 bytes are the old v1 layout (`<4fBf`); `serial_bridge_node` accepts
  both 21 and 34 during the transition (v1 leaves the new `ArmFeedback` fields at their defaults, `estimate_valid` false).
* **Bridge**: `serial_bridge_node` publishes `/arm_feedback` from this frame only with `arm_enabled:=true`; with `arm_enabled` false it ignores `0x02`.
* **Binary Layout**:
  ```c
  struct __attribute__((packed)) ArmFeedbackPacket {
      float    joint_angles[4];   // ESTIMATE, rad [waist, shoulder, elbow, wrist slot] (1e-4 rad fixed point inside the Mega)
      uint8_t  gripper_state;     // 1 = closed AND backed off (held), 0 = otherwise (opening, open, closing, dwell)
      float    current_amps;      // grip current, A, |ADC - zero| * 5 / 1023 / V_per_A; NaN when no sensor is detected at boot
      uint16_t gripper_us;        // gripper pulse estimate, us (open 1000 .. closed 2200, ASSUMED)
      uint16_t grip_adc_raw;      // A0 counts, last sample
      uint16_t grip_adc_zero;     // A0 counts at boot with the gripper idle (the ACS712 0 A offset, about 512)
      uint8_t  flags;             // bit0 moving, bit1 frozen (link lost), bit2 frozen (E-stop), bit3 grip contact (current stall),
                                  // bit4 grip held (backed off), bit5 current sensor valid, bit6 queue overflow (sticky),
                                  // bit7 0x13 ArmConfig received since boot
      uint8_t  queue_pending;     // waypoints queued behind the active one (0..3)
      uint8_t  waypoints_reached; // waypoints reached since boot (mod 256)
      uint32_t mega_ms;           // Mega millis() at the sample
  };
  ```

### 2.3 `0x10`: CmdVel Motion Target (RPi 5 $\to$ Mega @ 10–20 Hz)
Dispatches commanded forward linear and angular velocity to the open-loop motor drive: the Mega maps speed to PWM duty (duty = speed / 0.74 m/s, the firmware `V_FULL_DUTY_M_S`, no speed feedback, slew-limited). Per side the sign goes to a `DIR` pin and the magnitude to a `PWM` pin of one MD20Amp driver (2 drivers, owner decision 2026-12-17).

* **Payload Length**: 8 Bytes (`<2f`)
* **Binary Layout**:
  ```c
  struct __attribute__((packed)) CmdVelPacket {
      float linear_velocity_m_s;    // Linear speed in m/s (IEEE-754 float32)
      float angular_velocity_rad_s; // Rotational rate in rad/s (IEEE-754 float32)
  };
  ```

### 2.4 `0x11`: ArmCommand Target (RPi 5 $\to$ Mega, Event-Triggered; layout unchanged)
Target joint angles (radians) and gripper state. **Each new pose is a waypoint** (`include/arm_ramp.h`): the Mega queues it (1 active +
3 pending, fixed array) and ramps every joint toward the active waypoint at its rate. A waypoint is reached when every joint is at
its target AND the gripper has settled (open, or closed and backed off); then the next queued pose becomes active. A repeat of the last
received pose is ignored, so the Pi can stream its command (`serial_bridge_node` repeats the last 0x11 at 5 Hz). A full queue: the
newest pose replaces the last pending one (flag bit6). Angles are clamped to the joint limits (`robot_geometry.yaml`). The bridge sends `0x11`
only with `arm_enabled:=true` (the PoC has none).

* **Payload Length**: 17 Bytes (`<4fB`)
* **Binary Layout**:
  ```c
  struct __attribute__((packed)) ArmCommandPacket {
      float   target_joints[4]; // Target angles in radians (IEEE-754 float32); the wrist slot carries the fixed mount angle (3-DOF)
      uint8_t target_gripper;   // 0 = open, 1 = close (ramped; stops on a current stall or after the dwell, then backs off)
  };
  ```
* **Servo pulse**: `us = zero_us[i] + dir[i] * angle * 636.6 us/rad` (180 deg over 500..2500 us), per-joint `arm_servo_zero_us` /
  `arm_servo_dir` (owner measurement). The old map scaled the elbow -2..2 rad (229 deg) onto 180 deg: it turned 0.79x the command.

### 2.6 `0x13`: ArmConfig (RPi 5 $\to$ Mega, after each Mega boot and every 5 s; only with `arm_enabled:=true`)
* **Payload Length**: 13 Bytes (`<4HHBBB`)
  ```c
  struct __attribute__((packed)) ArmConfigPacket {
      uint16_t rate_mrad_s[4];   // ramp rate per joint, mrad/s, 50..6000 (default 1200, 1000, 1000, 1000)
      uint16_t grip_rate_us_s;   // gripper ramp, us/s, 100..10000 (default 1200)
      uint8_t  grip_backoff_us;  // back-off after the close, us (default 60): relieves the stall squeeze
      uint8_t  grip_stall_ca;    // contact current, 0.05 A units (default 12 = 0.6 A); used only with a sensor
      uint8_t  grip_dwell_10ms;  // stall time / dwell at the closed pulse before the back-off, 10 ms units (default 30)
  };
  ```
* An out-of-range rate refuses the whole frame. The firmware is built with the same defaults (`geometry_gen.h`), so a lost 0x13 is harmless.

### 2.5 `0x20`: IMUData (Mega $\to$ RPi 5 @ 100 Hz) - NOT SENT since 2026-12-15
**The BNO085 is wired to the Raspberry Pi I2C (owner 2026-12-15).** The firmware has `IMU_ENABLE 0` (default): the Mega does not start the sensor and sends no `0x20` frame, so `/imu/data` has exactly one publisher (`bno08x_driver` on the Pi, game rotation vector). `serial_bridge_node` still decodes `0x20` when `imu_source:=serial`; that needs firmware built with `-DIMU_ENABLE=1`. The text below describes that optional mode.
Streams fused orientation quaternions, gyroscope rates, and linear accelerations from the BNO085 sensor hub.
The default in `firmware/mega_controller/include/config.h` is `IMU_USE_GAME_ROTATION_VECTOR=0`: the standard **Rotation Vector** (full fusion, uses the magnetometer). Set it to 1 (a `-D` flag in `platformio.ini` or edit `config.h`) for the **Game Rotation Vector** (gyro + accelerometer only, no magnetometer) if the 6 drive motors or the steel frame disturb the heading; then the heading drifts (about 0.5 deg/min is a datasheet-class figure, NOT measured on this rover). Neither mode has run on a wired board.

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
   The Mega enforces a 500 ms command watchdog on `0x10` (`/cmd_vel`) and on `0x11` (`/arm_cmd`).
   * If no valid `0x10` packet arrives within **500 milliseconds**, the Mega drives all motor PWM outputs to 0% duty cycle (neutral electronic brake). If neither `0x10` nor `0x11` arrives for 500 ms (Pi link lost) the arm FREEZES: the servos hold the current estimate, the waypoint queue is cleared and the gripper keeps its state (a held payload is not dropped; only a pending gripper back-off still runs). The same freeze applies while the E-stop is latched. After the freeze the next new 0x11 pose is accepted.
2. **Normally-Closed Hardware E-Stop**:
   The physical Emergency Stop switch is wired normally-closed from Mega pin 30 to GND (internal pull-up). Healthy = switch closed = pin LOW. An open circuit (pressed, cut wire) reads HIGH (`ESTOP_ACTIVE_LEVEL HIGH` in `config.h`) and latches the E-stop.
   * Then the Mega zeroes all motor PWM outputs, freezes the arm and sends `estop_active = 1` in `0x01`.


---

## 4. Arduino Mega single link (decision 2026-11-27)

One Arduino Mega 2560 provides motor PWM, arm servos, the BNO085 IMU and the battery voltage. The Pi sees ONE USB-Serial port (`/dev/ttyMEGA`, udev alias in `tools/99-igvc-rover.rules`), and every frame type travels over it in both directions. `serial_bridge_node` opens that one port (`port:=/dev/ttyMEGA`). Same 0xAA frame, same XOR checksum, same 115200 8N1.

| Direction | MSG_ID | Frame | Rate | Payload bytes | Bytes on the wire |
|---|---|---|---|---|---|
| Mega -> Pi | `0x01` | EncoderState (no encoders: ticks 0; `seq` and the E-stop byte are the point) | 50 Hz | 29 | 33 |
| Mega -> Pi | `0x02` | ArmFeedback v2 (estimate, flags, timestamp; v1 = 21 B accepted) | 20 Hz | 34 | 38 |
| Mega -> Pi | `0x20` | IMUData (BNO085), NOT SENT with `IMU_ENABLE 0` (default) | 100 Hz | 40 | 44 |
| Mega -> Pi | `0x03` | BatteryVoltage | 5 Hz | 4 | 8 |
| Mega -> Pi | `0x04` | FlowSample (MTF-02P), NOT SENT with `MICOLINK_ENABLE 0` (default; the sensor is on the Pi UART) | at most 25 Hz | 12 | 16 |
| Mega -> Pi | `0x05` | Ultrasonic (5x top-plate: FL, FR, RL, RR, REAR) | ~6 Hz (one sensor every 33 ms) | 10 | 14 |
| Pi -> Mega | `0x10` | CmdVel | 10-20 Hz | 8 | 12 |
| Pi -> Mega | `0x11` | ArmCommand (waypoint) | event + 5 Hz repeat | 17 | 21 |
| Pi -> Mega | `0x13` | ArmConfig | each boot + every 5 s | 13 | 17 |
| Pi -> Mega | `0x12` | SoftEstop | on change, and 2 Hz once `/estop` was seen | 1 | 5 |

### 4.1 `0x03`: BatteryVoltage (Mega -> Pi @ 5 Hz)
* **Payload Length**: 4 Bytes (`<f`): battery voltage in volts (IEEE-754 float32), measured by a resistor divider into one Mega analog pin (10-bit ADC, 5 V reference). The divider ratio and the pin are hardware constants, to be set when the board is wired. Published by the bridge on `/battery_voltage` (`std_msgs/Float32`); the encoder-less speed estimate uses it to scale the motor model.

### 4.1a `0x04`: FlowSample (Mega -> Pi, at most 25 Hz, only while the MTF-02P streams) - NOT USED since 2026-12-15
**The MTF-02P is wired to the Pi UART `/dev/ttyAMA0` (owner 2026-12-15).** `serial_bridge_node` reads it itself (`flow_port`, MicoLink or MSPv2 auto-detected, `enable_flow_vo` true in `rover_params.yaml`) and ignores `0x04` while `flow_port` is set. The firmware has `MICOLINK_ENABLE 0`. The text below describes the old Mega path (`MICOLINK_ENABLE 1`, `flow_port` empty).
* **Source**: MicoAir MTF-02P on Mega USART1 (`Serial1`, RX1 = pin 19, TX1 = pin 18 unused; pins 14-19 are free in the rest of the firmware). The sensor speaks MicoLink (same as MTF-01): `[0xEF] [dev_id] [sys_id] [msg_id] [seq] [len <= 64] [payload] [checksum = uint8 sum of every byte from the head to the last payload byte]`. Only msg `0x51` RANGE_SENSOR (20 bytes) is used. Parser: `firmware/mega_controller/include/micolink.h` (byte state machine, one fixed buffer, no rescan: a frame right after a corrupt one is lost, the next one resynchronises). Sensor protocol: https://micoair.com/docs/decoding-micolink-messages-from-mtf-01/
* **Payload** (12 bytes, little-endian, `<IhhBBBB`): `distance_mm` u32 (0 = invalid, minimum valid 10), `flow_vel_x` i16, `flow_vel_y` i16 (cm/s at 1 m height), `flow_quality` u8, `flow_status` u8, `dis_status` u8, `strength` u8. `time_ms`, `precision` and the reserved bytes are not forwarded.
* **Pi side**: `serial_bridge_node` with `enable_flow_vo:=true` (default false) publishes `/vo_speed` (`geometry_msgs/Vector3Stamped`, frame `base_link`): `x = sign_x * flow_vel * 0.01 * height`, `height = distance_mm / 1000 - flow_height_offset_m`, `z = flow_quality / 255`. `z = 0` (ignore) when the distance is below 10 mm, the height is not positive, or `flow_status` is not in `flow_good_status` (not set = accept all). Parameters `flow_swap_axes`, `flow_sign_x`, `flow_sign_y`, `flow_height_offset_m`, `flow_good_status`. Pure code: `src/igvc_control/igvc_control/micolink_flow.py`. Use it with `speed_source:=flow`, and do NOT run the sim flow sensor or `visual_odometry_node` at the same time (one `/vo_speed` publisher).
* **UNVERIFIED (bench items)**: the sensor UART baud (`MICOLINK_BAUD` in `config.h`, 115200 is a guess), the sensor TX logic level and the level shifter into the 5 V Mega RX1, the byte order of the sensor payload (little-endian assumed), the meaning of `flow_status` and `flow_quality`, the axis directions and signs of the sensor against the rover frame (REP 103: x forward, y left), and the height offset (sensor to ground contact plane).

### 4.1b `0x12`: SoftEstop (Pi -> Mega)
* **Payload Length**: 1 Byte: `1` = latch the software E-stop, `0` = clear. `serial_bridge_node` sends it on every `/estop` change and again at 2 Hz once `/estop` has been seen. The Mega latches on a `1` or on an open hardware circuit (pin 30), and clears only on a `0` frame while the pin reads healthy. To clear it from a terminal publish `true`, then `false` (a true to false edge is needed). Not bench-tested.

### 4.2 Link budget
Mega -> Pi without the IMU frame (the default, `IMU_ENABLE 0`): 50 x 33 + 20 x 38 + 6 x 14 + 5 x 8 = 2,534 B/s (22 % of 11,520 B/s, 115200 8N1). With the IMU at 100 Hz (`IMU_ENABLE 1`) add 100 x 44 = 4,400 B/s, a total of 6,934 B/s (60 %). The flow frame, if the sensor is on the Mega, adds 25 x 16 = 400 B/s. Pi -> Mega: about 20 x 12 = 240 B/s for `0x10`, plus with the arm on 5 x 21 = 105 B/s for `0x11` and 17 B every 5 s for `0x13`. The two directions do not compete (full duplex). If the IMU rate is raised, move the link to 230400 baud on both ends.

### 4.3 Receive rules (verified by `tests/test_serial_bridge_single_port.py`)
The bridge drops, without publishing and without losing the next good frame: bytes before a start byte, a frame with a bad checksum, an unknown MSG_ID, a known MSG_ID with the wrong length, and it reassembles a frame split across reads.

### 4.4 Safety on the Mega (implemented in `firmware/mega_controller`, compiles; behaviour NOT verified on a board)
* 500 ms watchdog on `0x10`: no valid frame in 500 ms drives every motor PWM to 0.
* Hardware E-stop input (pin 30, normally-closed switch to GND with the internal pull-up; healthy reads LOW, the E-stop level is HIGH): pressed or cut wire -> all PWM 0, arm frozen and `estop_active = 1` in `0x01`.
* The Mega has 8 KB SRAM and 5 V logic; see CLAUDE.md section 1 for the constraints (timer PWM at 20 kHz, Servo library timer, BNO085 logic level and library size).

### 4.5 Firmware and tests
`firmware/mega_controller` (PlatformIO, `megaatmega2560`) implements this section. Its frame layer (`include/protocol.h`) is tested against the Python bridge on the host by `tests/test_mega_firmware_protocol.py`. Timing, PWM, watchdog, E-stop, servos and the BNO085 are bench items (see the firmware README).
