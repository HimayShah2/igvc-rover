#pragma once
#include <Arduino.h>

// ============ ARDUINO MEGA 2560 PIN MAP (PROPOSED, UNVERIFIED: no board is wired yet) ============
// 5 V logic. Pins drive signal inputs only (BTS7960 RPWM/LPWM, servo signal, E-stop sense).

// --- Motor PWM: 20 kHz on Timer3 (pins 5, 2) and Timer4 (pins 6, 7) ---
// Open loop (no encoders): all three motors on a side get the same duty, so each side uses
// ONE R/L PWM pair, fanned out to the three BTS7960 modules of that side (confirm wiring).
// Do NOT move these to pins 44-46 (Timer5 belongs to the Servo library) or 4/13 (Timer0 = millis).
#define PIN_LEFT_PWM_R    5   // OC3A
#define PIN_LEFT_PWM_L    2   // OC3B
#define PIN_RIGHT_PWM_R   6   // OC4A
#define PIN_RIGHT_PWM_L   7   // OC4B
#define PWM_TOP           400 // phase-correct, no prescaler: 16 MHz / (2 * 400) = 20 kHz (BTS7960 max 25 kHz)

// --- Arm servos (Servo library, Timer5; any digital pins) ---
#define PIN_SERVO_WAIST     22
#define PIN_SERVO_SHOULDER  23
#define PIN_SERVO_ELBOW     24
#define PIN_SERVO_WRIST     25
#define PIN_SERVO_GRIPPER   26
#define SERVO_MIN_US 500
#define SERVO_MAX_US 2500

// --- Analog inputs (10-bit, 5 V reference) ---
#define PIN_GRIP_CURRENT_ADC A0
#define PIN_BATTERY_ADC      A1
// Placeholder divider: 30 k top / 10 k bottom -> ratio 4.0 (14.6 V -> 3.65 V). SET TO THE REAL DIVIDER.
#define BATTERY_DIVIDER_RATIO 4.0f
// ACS712-style / shunt amp scaling used by the ESP32 arm code: amps = volts / 0.5 (UNVERIFIED for the real sensor).
#define GRIP_AMPS_PER_VOLT    2.0f

// --- E-stop: active LOW, internal pull-up (I2C on 20/21 and USART1 on 18/19 are left free) ---
#define PIN_ESTOP 30

// --- BNO085 on I2C (SDA 20, SCL 21). Address 0x4A, alternate 0x4B; both are tried at start. ---
#define BNO_ADDR_PRIMARY   0x4A
#define BNO_ADDR_ALTERNATE 0x4B
#ifndef IMU_USE_GAME_ROTATION_VECTOR
#define IMU_USE_GAME_ROTATION_VECTOR 1  // gyro+accel only, avoids motor/steel magnetic interference
#endif

// ============ KINEMATICS / MOTOR MODEL ============
// Keep TRACK_WIDTH and WHEEL_RADIUS equal to src/igvc_bringup/config (single geometry file, see docs/PLAN_NEXT_PHASE.md Phase H).
const float TRACK_WIDTH   = 0.653f;  // m: left-to-right wheel centre distance from the PDFs (URDF track_width, rover_params wheel_separation); the ESP32 firmware's 0.58 was stale
const float WHEEL_RADIUS  = 0.10f;   // m
// RMCS-5030: 60 RPM no-load at 12 V -> wheel speed at 100 % duty on a nominal 12 V battery.
// The Mega does NOT compensate for battery voltage: the Pi motor model (speed_fusion.py) already
// scales by V_batt / V_nom, compensating here too would count it twice.
const float V_FULL_DUTY_M_S = (60.0f / 60.0f) * 2.0f * PI * WHEEL_RADIUS;  // 0.628 m/s

// ============ SAFETY / PROTOCOL ============
#define WATCHDOG_TIMEOUT_MS 500
#define PROTOCOL_START_BYTE 0xAA
#define MSG_ENCODER_STATE   0x01
#define MSG_ARM_FEEDBACK    0x02
#define MSG_BATTERY         0x03
#define MSG_CMD_VEL         0x10
#define MSG_ARM_CMD         0x11
#define MSG_IMU_DATA        0x20
