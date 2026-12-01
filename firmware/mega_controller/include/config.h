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

// --- E-stop input (I2C on 20/21 and USART1 on 18/19 are left free) ---
// ASSUMPTION (hardware team, please wire to this): a NORMALLY-CLOSED (NC) mushroom switch between PIN_ESTOP and GND, with the
// internal pull-up on. Healthy = switch closed = pin LOW. Pressed, OR a cut/unplugged wire, = OPEN circuit = pin HIGH = E-STOP.
// A normally-open switch with active-LOW logic would fail unsafe (a cut wire reads "not pressed"), so it is NOT used.
// Consequence: with no switch fitted the Mega stays in E-stop. On the bench, jumper pin 30 to GND.
#define PIN_ESTOP 30
#define ESTOP_ACTIVE_LEVEL HIGH
#define ESTOP_RELEASE_DEBOUNCE_MS 50   // pin must read healthy this long before it counts as released (engaging is immediate)

// --- BNO085 on I2C (SDA 20, SCL 21). Address 0x4A, alternate 0x4B; both are tried at start. ---
#define BNO_ADDR_PRIMARY   0x4A
#define BNO_ADDR_ALTERNATE 0x4B
#ifndef IMU_USE_GAME_ROTATION_VECTOR
#define IMU_USE_GAME_ROTATION_VECTOR 0  // 0 = standard rotation vector (with mag / fusion); override with -D in platformio.ini
#endif
#define IMU_REINIT_MS        500    // no BNO085 report for this long (or an I2C timeout): restart the bus and the sensor
#define IMU_REINIT_PERIOD_MS 1000   // at most one restart per this period (imuStart() blocks for some 100 ms)

// --- MicoAir MTF-02P optical flow + ToF on USART1 (Serial1: TX1 = pin 18, RX1 = pin 19) ---
// Pins 14-19 (USART3/2/1) are unused by the rest of this firmware; Serial0 (pins 0/1) is the USB link to the Pi. Only RX1 (pin 19) is
// needed. The sensor TX is 3.3 V logic (UNVERIFIED: check the MTF-02P datasheet): it must go through a level shifter (or at least a
// divider) into the 5 V Mega RX1. Do not connect the Mega TX1 (5 V) to the sensor RX without a shifter either.
#ifndef MICOLINK_ENABLE
#define MICOLINK_ENABLE 1
#endif
// TODO-bench: UNVERIFIED baud rate. The MicoLink page does not state it; 115200 is a guess. Read the MTF-02P datasheet or scope the TX line.
#ifndef MICOLINK_BAUD
#define MICOLINK_BAUD 115200
#endif
#define MICOLINK_FWD_MIN_MS 40   // forward at most one 0x04 frame per 40 ms (25 Hz, 16 B each = 400 B/s on the Pi link)
#define MICOLINK_STALE_MS   500  // informational: the Pi sees the loss as missing 0x04 frames

// ============ KINEMATICS / MOTOR MODEL ============
// TRACK_WIDTH and WHEEL_RADIUS come from src/igvc_description/config/robot_geometry.yaml (single geometry file):
// edit the yaml, then run tools/geometry/gen_firmware_geometry.py to regenerate geometry_gen.h.
#include "geometry_gen.h"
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
#define MSG_FLOW            0x04   // Mega -> Pi, LEN 12: MTF-02P optical flow + ToF (see micolink.h FlowPacket)
#define MSG_CMD_VEL         0x10
#define MSG_ARM_CMD         0x11
#define MSG_ESTOP_SW        0x12   // Pi -> Mega, LEN 1: 1 = latch software E-stop, 0 = clear (ignored while the pin is active)
#define MSG_IMU_DATA        0x20
#define IMU_STALE_MS        100    // no BNO085 report for this long: stop sending 0x20 so the Pi sees the loss
