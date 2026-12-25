#pragma once
#include <Arduino.h>

// ============ ARDUINO MEGA 2560 PIN MAP (PROPOSED, UNVERIFIED: no board is wired yet) ============
// 5 V logic. Pins drive signal inputs only (motor driver PWM/DIR, servo signal, E-stop sense).

// --- Motor drivers: 2x Rhino MD20Amp, ONE single-channel driver per side (owner decision 2026-12-17, replaces the 6 BTS7960) ---
// Sign-magnitude interface (Robokits RMCS-2313 manual / Cytron MD20A datasheet, Cytron-equivalent design; the exact MD20Amp page
// was not found): PWM high = drive, PWM low = BRAKE (both outputs low), DIR selects the direction (DIR low: MA+, MB-).
// PWM DC..20 kHz; 20 A continuous; the on-board limiter CHOPS the PWM at the peak limit (DIP S1/S2: 60/40/16 A), it does not latch off.
// Open loop (no encoders): all three motors of a side are wired in parallel on that side's driver and get the same duty.
// PWM on Timer3 channel A (pin 5) and Timer4 channel A (pin 6), 20 kHz. DIR on pins 2 and 7 as plain digital outputs (the
// OC3B / OC4B compare outputs are switched off). Do NOT move these to pins 44-46 (Timer5 = Servo library) or 4/13 (Timer0 = millis).
#define PIN_LEFT_PWM      5   // OC3A -> left MD20Amp PWM
#define PIN_LEFT_DIR      2   // digital -> left MD20Amp DIR
#define PIN_RIGHT_PWM     6   // OC4A -> right MD20Amp PWM
#define PIN_RIGHT_DIR     7   // digital -> right MD20Amp DIR
#define PWM_TOP           400 // phase-correct, no prescaler: 16 MHz / (2 * 400) = 20 kHz (MD20Amp max 20 kHz)
// DIR level that makes a side drive FORWARD. Bench: if one side runs backwards, swap MA/MB of its motors (preferred) or flip this.
#define LEFT_DIR_FORWARD_LEVEL   HIGH  // owner teleop 2026-12-17: with LOW the left side ran backwards (i = CCW, j = forward)
#define RIGHT_DIR_FORWARD_LEVEL  LOW

// --- Arm servos (Servo library, Timer5; any digital pins) ---
#define PIN_SERVO_WAIST     22
#define PIN_SERVO_SHOULDER  23
#define PIN_SERVO_ELBOW     24
#define PIN_SERVO_WRIST     25      // only used with ARM_HAS_WRIST 1
#ifndef ARM_HAS_WRIST
#define ARM_HAS_WRIST 0                 // the real arm is 3-DOF (waist, shoulder, elbow) + gripper servo: no wrist servo (2026-12-03)
#endif
#define PIN_SERVO_GRIPPER   26
#define SERVO_MIN_US 500
#define SERVO_MAX_US 2500

// --- Analog inputs (10-bit, 5 V reference) ---
#define PIN_GRIP_CURRENT_ADC A0
#define PIN_BATTERY_ADC      A1
// Real divider (owner 2026-12-16): 100 k top / 33 k bottom + 100 nF to GND -> ratio (100+33)/33 = 4.0303 (14.6 V -> 3.62 V on A1).
// Calibrated 2026-12-17: multimeter 13.3 V while the Mega reported 13.14 V with 4.0303 -> 4.0303 * 13.3 / 13.14 = 4.079
// (also absorbs the USB 5 V reference error of the ADC; re-check if the Mega is powered differently).
#define BATTERY_DIVIDER_RATIO 4.079f
// Grip current sensor (ACS712-class, NOT bought): amps = (ADC - zero) * 5 V / 1023 / GRIP_SENSOR_V_PER_A (geometry_gen.h,
// robot_geometry.yaml grip_sensor_v_per_a). The zero (about 2.5 V = 512 counts at 0 A) is measured at boot with the gripper idle
// (the old code had no zero offset and read about 5 A at rest). A zero outside the window below, or a noisy pin (nothing wired),
// marks the sensor ABSENT: 0x02 then carries NaN amps and the Pi grip check falls back to time.
#define GRIP_ZERO_MIN_COUNTS  410   // 2.0 V
#define GRIP_ZERO_MAX_COUNTS  614   // 3.0 V
#define GRIP_ZERO_MAX_SPREAD  12    // max - min of the boot samples (a floating pin wanders more)
#define ARM_STEP_MS           20    // arm ramp period (the measured dt is used, so a longer loop pass keeps the average rate)
#define ARM_FEEDBACK_MS       50    // 0x02 at 20 Hz

// --- E-stop input (I2C on 20/21 and USART1 on 18/19 are left free) ---
// ASSUMPTION (hardware team, please wire to this): a NORMALLY-CLOSED (NC) mushroom switch between PIN_ESTOP and GND, with the
// internal pull-up on. Healthy = switch closed = pin LOW. Pressed, OR a cut/unplugged wire, = OPEN circuit = pin HIGH = E-STOP.
// A normally-open switch with active-LOW logic would fail unsafe (a cut wire reads "not pressed"), so it is NOT used.
// Consequence: with no switch fitted the Mega stays in E-stop. On the bench, jumper pin 30 to GND.
#define PIN_ESTOP 30
// Owner 2026-12-18: hardware E-stop input OFF (pin 30 ignored: an open wire latched every run). 1 = latch on an open pin 30 again.
// The 500 ms /cmd_vel watchdog and the software E-stop (0x12) stay active.
#define ESTOP_PIN_ENABLED 0
#define ESTOP_ACTIVE_LEVEL HIGH
#define ESTOP_RELEASE_DEBOUNCE_MS 50   // pin must read healthy this long before it counts as released (engaging is immediate)

// BNO085: wired to the Raspberry Pi 5 I2C (owner 2026-12-15; Pi nodes bno08x_driver / bno085_i2c_node publish /imu/data). IMU_ENABLE 0 = the Mega does not
// start the sensor and sends NO 0x20 frame, so there is exactly one /imu/data publisher. Set 1 only to put the BNO085 back on the Mega I2C.
#ifndef IMU_ENABLE
#define IMU_ENABLE 0
#endif
// --- BNO085 on I2C (SDA 20, SCL 21), used only with IMU_ENABLE 1. Address 0x4A, alternate 0x4B; both are tried at start. ---
#define BNO_ADDR_PRIMARY   0x4A
#define BNO_ADDR_ALTERNATE 0x4B
#ifndef IMU_USE_GAME_ROTATION_VECTOR
#define IMU_USE_GAME_ROTATION_VECTOR 1  // 1 = game rotation vector (gyro + accel, NO magnetometer: motors / steel disturb a compass; the yaw is zeroed at start anyway). 0 = rotation vector with mag. Re-flash needed; not bench-verified
#endif
#define IMU_REINIT_MS        500    // no BNO085 report for this long (or an I2C timeout): restart the bus and the sensor
#define IMU_REINIT_PERIOD_MS 1000   // at most one restart per this period (imuStart() blocks for some 100 ms)

// --- MicoAir MTF-02P optical flow + ToF: wired DIRECTLY to the Raspberry Pi 5 UART /dev/ttyAMA0 (3.3 V, no level shifter; hardware-tested on the Pi,
// merged 2026-12-15). The Pi reads it (serial_bridge_node parameter flow_port), so the Mega parser is OFF. Set MICOLINK_ENABLE to 1 only to move the
// sensor back to Mega USART1 (Serial1: RX1 = pin 19) through a 3.3 V <-> 5 V level shifter; then leave flow_port empty on the Pi.
#ifndef MICOLINK_ENABLE
#define MICOLINK_ENABLE 0
#endif
// Baud 115200, LVTTL (3.3 V) logic: from the vegadrones.in MTF-02P listing (reseller page, not the MicoAir datasheet). Scope TX to confirm.
#ifndef MICOLINK_BAUD
#define MICOLINK_BAUD 115200
#endif
#define MICOLINK_FWD_MIN_MS 40   // forward at most one 0x04 frame per 40 ms (25 Hz, 16 B each = 400 B/s on the Pi link)
#define MICOLINK_STALE_MS   500  // informational: the Pi sees the loss as missing 0x04 frames

// --- 5x Ultrasonic sensors (4 top-plate corners + 1 rear center; Mega -> Pi frame 0x05) ---
// Pins 32..41, consecutive (TRIG, ECHO per sensor). Taken 2026-12-15 from the Pi-tested config.h (the owner's tested rover). 23 and 25 stay with the servos.
#ifndef ULTRASONIC_ENABLE
#define ULTRASONIC_ENABLE 1
#endif
#define ULTRASONIC_COUNT           5
#define PIN_US_FL_TRIG             32
#define PIN_US_FL_ECHO             33
#define PIN_US_FR_TRIG             34
#define PIN_US_FR_ECHO             35
#define PIN_US_RL_TRIG             36
#define PIN_US_RL_ECHO             37
#define PIN_US_RR_TRIG             38
#define PIN_US_RR_ECHO             39
#define PIN_US_REAR_TRIG           40
#define PIN_US_REAR_ECHO           41
#define ULTRASONIC_PERIOD_MS       33     // ping 1 sensor every 33 ms round-robin (HC-SR04 guides: >= 33 ms between pings, no echo crosstalk) -> ~6 Hz full 5-sensor sweep
#define ULTRASONIC_ECHO_TIMEOUT_US 15000UL
#define ULTRASONIC_MIN_MM          50
#define ULTRASONIC_MAX_MM          2500

// ============ KINEMATICS / MOTOR MODEL ============
// TRACK_WIDTH and WHEEL_RADIUS come from src/igvc_description/config/robot_geometry.yaml (single geometry file):
// edit the yaml, then run tools/geometry/gen_firmware_geometry.py to regenerate geometry_gen.h.
#include "geometry_gen.h"
// Rhino IG32 60 RPM 40 kg.cm (same rating as the RMCS-5030): 60 RPM no-load at 12 V -> wheel speed at 100 % duty on a nominal 12 V
// battery. The 4S LiFePO4 pack is 12.8 V nominal, up to 14.6 V on charge: full duty then runs the motors above their 12 V rating.
// The Mega does NOT compensate for battery voltage: the Pi motor model (speed_fusion.py) already
// scales by V_batt / V_nom, compensating here too would count it twice.
// Measured speed gain (owner tape runs 2026-12-17, battery 13.1 V, rover on the floor): cmd 0.10 m/s -> 0.125 m/s (1.25),
// cmd 0.20 -> 0.275 m/s (1.375); mean 1.31. The motors turn faster than the 60 RPM no-load spec at 12 V, so full duty is
// about 0.565 * 1.31 = 0.74 m/s. Dividing by the measured value makes a command come out at the real speed.
// Re-measure with tools/calibration/motor_calibration.py straight after a change of wheels, motors or battery.
#define MOTOR_SPEED_GAIN 1.31f
const float V_FULL_DUTY_M_S = (60.0f / 60.0f) * 2.0f * PI * WHEEL_RADIUS * MOTOR_SPEED_GAIN;  // 0.74 m/s with r 0.09 m
// Duty ramps (owner 2026-12-17: smooth starts and stops, no jerks): duty change per second on each side.
// Speeding up: 1.0 = 0 to full in 1.0 s (about 0.57 m/s^2). Slowing down or reversing toward 0: 2.0 = full to 0 in 0.5 s
// (about 1.13 m/s^2); the planner plans its stops with max_decel 1.0 m/s^2 (rover_params.yaml), below this, so it never
// expects a harder stop than the ramp gives. (Was one 4.0 for both = 0.25 s, 2026-12-04.)
// The E-stop and the 500 ms watchdog are NOT ramped: they cut the PWM at once (safety).
#define MOTOR_ACCEL_SLEW_PER_S 1.0f
#define MOTOR_DECEL_SLEW_PER_S 2.0f
// Static-friction deadband (UNMEASURED, 0 = off): the smallest duty that turns the wheels on the floor. A non-zero command is
// mapped to MOTOR_MIN_DUTY + (1 - MOTOR_MIN_DUTY) * |d|. Measure on the bench: raise duty from 0 until the rover creeps.
#define MOTOR_MIN_DUTY 0.0f

// ============ SAFETY / PROTOCOL ============
#define WATCHDOG_TIMEOUT_MS 500
#define PROTOCOL_START_BYTE 0xAA
#define MSG_ENCODER_STATE   0x01
#define MSG_ARM_FEEDBACK    0x02
#define MSG_BATTERY         0x03
#define MSG_FLOW            0x04   // Mega -> Pi, LEN 12: MTF-02P optical flow + ToF (see micolink.h FlowPacket)
#define MSG_CMD_VEL         0x10
#define MSG_ARM_CMD         0x11
#define MSG_ESTOP_SW        0x12   // Pi -> Mega, LEN 1: 1 = latch software E-stop, 0 = clear (ignored while the pin is active)
#define MSG_ARM_CONFIG      0x13   // Pi -> Mega, LEN 13: ramp rates + gripper squeeze (docs/mega_protocol.md 2.6)
#define MSG_ULTRASONIC      0x05   // Mega -> Pi, LEN 10: uint16_t range_mm[5] (FL, FR, RL, RR, REAR)
#define MSG_IMU_DATA        0x20
#define IMU_STALE_MS        100    // no BNO085 report for this long: stop sending 0x20 so the Pi sees the loss
