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
// 6 Motors: Bank Left (M1, M2, M3), Bank Right (M4, M5, M6)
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
#define M6_PWM_R 21
#define M6_PWM_L 22

// ================= ENCODER INPUT PINS =================
// Channel A and B for quadrature direction sensing
#define ENC1_A 34
#define ENC1_B 35
#define ENC2_A 32
#define ENC2_B 33
#define ENC3_A 4
#define ENC3_B 16

#define ENC4_A 18
#define ENC4_B 19
#define ENC5_A 23
#define ENC5_B 0

// ================= 4-DOF MANIPULATOR & GRIPPER SERVO PINS =================
// MG996R Metal-Gear Servos (50 Hz PWM via LEDC)
#define SERVO_WAIST_PIN    1
#define SERVO_SHOULDER_PIN 3
#define SERVO_ELBOW_PIN    6  // Remappable to available GPIO or I2C PCA9685
#define SERVO_WRIST_PIN    7
#define SERVO_GRIPPER_PIN  8

// Analog ADC Current Sensor for Gripper Stall / Force Closure (Input-only Pin 36)
#define CURRENT_SENSE_PIN  36

// Hardware E-Stop pin (Active LOW, internal/external pull-up, Input-only Pin 39)
#define ESTOP_PIN          39
#define PIN_ESTOP          ESTOP_PIN

// Watchdog timeout in milliseconds per AGENTS.md Section 5
#define WATCHDOG_TIMEOUT_MS 500

// ================= PROTOCOL CONSTANTS =================
#define PROTOCOL_START_BYTE 0xAA
#define MSG_ENCODER_STATE   0x01
#define MSG_ARM_FEEDBACK    0x02
#define MSG_CMD_VEL         0x10
#define MSG_ARM_CMD         0x11
