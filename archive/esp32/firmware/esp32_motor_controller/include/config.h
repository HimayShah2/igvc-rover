#pragma once
#include <Arduino.h>

// ================= PHYSICAL CONSTANTS =================
// Wheel radius r = 0.10 m (200 mm diameter)
// Track width W = 0.58 m
// RMCS-5030 encoder CPR = 39,524 ticks per output shaft revolution
const float WHEEL_RADIUS = 0.10f;
const float TRACK_WIDTH = 0.58f;
const float CPR = 39524.0f;
const float TICKS_PER_METER = CPR / (2.0f * PI * WHEEL_RADIUS);

// ================= MOTOR DRIVE PINS (BTS7960 Dual H-Bridge) =================
// 6 Motors: Bank Left (M1, M2, M3), Bank Right (M4, M5/M6 shared rear bus)
// Driven by 20 kHz LEDC PWM (8-bit resolution: 0-255).
// M5 & M6 share right-rear PWM bus so GPIO 21 is dedicated to ENC6_B and GPIO 39 stays dedicated to E-Stop.
#define M1_PWM_R 25
#define M1_PWM_L 26
#define M2_PWM_R 27
#define M2_PWM_L 14
#define M3_PWM_R 12
#define M3_PWM_L 13

#define M4_PWM_R 15
#define M4_PWM_L 2
#define M5_PWM_R 17
#define M5_PWM_L 5

// ================= ENCODER INPUT PINS (6x Quadrature Channels) =================
// Dual-channel (A + B) for bidirectional rotation sensing
#define ENC1_A 34  // Left Front (Input-only pin)
#define ENC1_B 35
#define ENC2_A 32  // Left Middle
#define ENC2_B 33
#define ENC3_A 4   // Left Rear
#define ENC3_B 16

#define ENC4_A 18  // Right Front
#define ENC4_B 19
#define ENC5_A 23  // Right Middle
#define ENC5_B 0
#define ENC6_A 36  // Right Rear (Input-only VP pin)
#define ENC6_B 21  // Right Rear (Bidirectional GPIO, freed from shared M5/M6 bank)

// ================= SAFETY & WATCHDOG =================
// Hardware E-Stop pin (Active LOW, external 10k pull-up resistor required on input-only GPIO 39)
// Per AGENTS.md Section 5: 500ms failsafe watchdog
#define ESTOP_PIN          39
#define PIN_ESTOP          ESTOP_PIN
#define WATCHDOG_TIMEOUT_MS 500

// Protocol Message IDs (AGENTS.md Section 5)
#define PROTOCOL_START_BYTE 0xAA
#define MSG_ENCODER_STATE   0x01
#define MSG_CMD_VEL         0x10
