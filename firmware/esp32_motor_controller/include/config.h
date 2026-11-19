#pragma once
#include <Arduino.h>

// ================= MOTOR PIN DEFINITIONS =================
// 6 Motors, driven by 3x Dual BTS7960 H-Bridges
// Motor 1: Front-Left, Motor 2: Mid-Left, Motor 3: Rear-Left
// Motor 4: Front-Right, Motor 5: Mid-Right, Motor 6: Rear-Right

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

// Encoders (Phase A, B)
#define ENC1_A 34
#define ENC1_B 35
#define ENC2_A 36
#define ENC2_B 39
#define ENC3_A 32
#define ENC3_B 33

#define ENC4_A 4
#define ENC4_B 16
#define ENC5_A 18
#define ENC5_B 19
#define ENC6_A 23
#define ENC6_B 0

// Hardware E-Stop pin (Active LOW)
#define ESTOP_PIN 35

// Protocol constants
#define PROTOCOL_START_BYTE 0xAA
#define MSG_ENCODER_STATE   0x01
#define MSG_ARM_FEEDBACK    0x02
#define MSG_CMD_VEL         0x10
#define MSG_ARM_CMD         0x11
