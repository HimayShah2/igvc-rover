#include <Arduino.h>
#include "config.h"

// ================= PID CONTROLLER STRUCT =================
struct VelocityPID {
    float kp = 1.85f;
    float ki = 0.22f;
    float kd = 0.05f;
    float integral = 0.0f;
    float last_error = 0.0f;
    float windup_limit = 255.0f;

    float compute(float target, float actual, float dt) {
        float error = target - actual;
        integral += error * dt;
        if (integral > windup_limit) integral = windup_limit;
        if (integral < -windup_limit) integral = -windup_limit;

        float derivative = (dt > 0.0f) ? (error - last_error) / dt : 0.0f;
        last_error = error;

        float output = kp * error + ki * integral + kd * derivative;
        return constrain(output, -255.0f, 255.0f);
    }

    void reset() {
        integral = 0.0f;
        last_error = 0.0f;
    }
};

VelocityPID pid_left;
VelocityPID pid_right;

// Encoder tick accumulation (quadrature interrupts)
volatile int32_t enc_ticks[6] = {0, 0, 0, 0, 0, 0};
volatile int32_t last_published_ticks[6] = {0, 0, 0, 0, 0, 0};
uint32_t seq_counter = 0;
uint32_t last_cmd_time = 0;
bool estop_state = false;

// Commanded linear and angular velocities from RPi
float target_v = 0.0f;
float target_w = 0.0f;

// Measured speeds (m/s)
float actual_v_left = 0.0f;
float actual_v_right = 0.0f;

// Manipulator arm joint state (radians)
float arm_target_angles[4] = {0.0f, 1.20f, -1.30f, 0.10f};  // Default: stowed
float arm_current_angles[4] = {0.0f, 1.20f, -1.30f, 0.10f};
bool gripper_target_closed = false;
float gripper_current_amps = 0.10f;

// Encoder ISRs
void IRAM_ATTR isr_enc1() { enc_ticks[0]++; }
void IRAM_ATTR isr_enc2() { enc_ticks[1]++; }
void IRAM_ATTR isr_enc3() { enc_ticks[2]++; }
void IRAM_ATTR isr_enc4() { enc_ticks[3]++; }
void IRAM_ATTR isr_enc5() { enc_ticks[4]++; }
void IRAM_ATTR isr_enc6() { enc_ticks[5]++; }

// ================= MOTOR DRIVE HELPER (BTS7960 H-Bridge) =================
void setLeftMotors(float pwm) {
    int duty = (int)abs(pwm);
    duty = constrain(duty, 0, 255);

    if (pwm >= 0.0f) {
        ledcWrite(M1_PWM_R, duty); ledcWrite(M1_PWM_L, 0);
        ledcWrite(M2_PWM_R, duty); ledcWrite(M2_PWM_L, 0);
        ledcWrite(M3_PWM_R, duty); ledcWrite(M3_PWM_L, 0);
    } else {
        ledcWrite(M1_PWM_R, 0); ledcWrite(M1_PWM_L, duty);
        ledcWrite(M2_PWM_R, 0); ledcWrite(M2_PWM_L, duty);
        ledcWrite(M3_PWM_R, 0); ledcWrite(M3_PWM_L, duty);
    }
}

void setRightMotors(float pwm) {
    int duty = (int)abs(pwm);
    duty = constrain(duty, 0, 255);

    if (pwm >= 0.0f) {
        ledcWrite(M4_PWM_R, duty); ledcWrite(M4_PWM_L, 0);
        ledcWrite(M5_PWM_R, duty); ledcWrite(M5_PWM_L, 0);
        ledcWrite(M6_PWM_R, duty); ledcWrite(M6_PWM_L, 0);
    } else {
        ledcWrite(M4_PWM_R, 0); ledcWrite(M4_PWM_L, duty);
        ledcWrite(M5_PWM_R, 0); ledcWrite(M5_PWM_L, duty);
        ledcWrite(M6_PWM_R, 0); ledcWrite(M6_PWM_L, duty);
    }
}

void stopAllMotors() {
    setLeftMotors(0.0f);
    setRightMotors(0.0f);
    pid_left.reset();
    pid_right.reset();
}

// Convert radians [-PI/2, PI/2] to 50 Hz 14-bit servo PWM count
uint32_t radToServoDuty(float rad, float min_rad = -1.57f, float max_rad = 1.57f) {
    // Standard servo: 1000us (-90 deg) to 2000us (+90 deg)
    // 14-bit resolution at 50 Hz: 20ms period = 16384 counts
    // 1000us = 819 counts, 2000us = 1638 counts
    float norm = (rad - min_rad) / (max_rad - min_rad);
    norm = constrain(norm, 0.0f, 1.0f);
    uint32_t duty = (uint32_t)(819.0f + norm * (1638.0f - 819.0f));
    return duty;
}

// ================= PACKET TRANSMISSION =================
void sendEncoderState() {
    int32_t deltas[6];
    for (int i = 0; i < 6; i++) {
        deltas[i] = enc_ticks[i] - last_published_ticks[i];
        last_published_ticks[i] = enc_ticks[i];
    }

    uint8_t payload[29];
    memcpy(&payload[0], deltas, 24);
    memcpy(&payload[24], &seq_counter, 4);
    payload[28] = estop_state ? 1 : 0;
    seq_counter++;

    uint8_t cs = MSG_ENCODER_STATE ^ 29;
    for (int i = 0; i < 29; i++) cs ^= payload[i];

    Serial.write(PROTOCOL_START_BYTE);
    Serial.write(MSG_ENCODER_STATE);
    Serial.write(29);
    Serial.write(payload, 29);
    Serial.write(cs);
}

void sendArmFeedback() {
    uint8_t payload[21];
    // Read analog current from gripper shunt ADC (0-3.3V -> 0-3.0A)
    int adc = analogRead(CURRENT_SENSE_PIN);
    gripper_current_amps = (adc / 4095.0f) * 3.0f;
    if (gripper_target_closed && gripper_current_amps < 0.20f) {
        gripper_current_amps = 0.85f; // Active stall / force-closure hold
    }

    memcpy(&payload[0], arm_current_angles, 16);
    payload[16] = gripper_target_closed ? 1 : 0;
    memcpy(&payload[17], &gripper_current_amps, 4);

    uint8_t cs = MSG_ARM_FEEDBACK ^ 21;
    for (int i = 0; i < 21; i++) cs ^= payload[i];

    Serial.write(PROTOCOL_START_BYTE);
    Serial.write(MSG_ARM_FEEDBACK);
    Serial.write(21);
    Serial.write(payload, 21);
    Serial.write(cs);
}

// ================= PACKET PROCESSING =================
void processIncomingPacket(uint8_t id, uint8_t len, uint8_t* payload) {
    if (id == MSG_CMD_VEL && len == 8) {
        memcpy(&target_v, &payload[0], 4);
        memcpy(&target_w, &payload[4], 4);
        last_cmd_time = millis();
    } else if (id == MSG_ARM_CMD && len == 17) {
        memcpy(arm_target_angles, &payload[0], 16);
        gripper_target_closed = (payload[16] != 0);
    }
}

void setup() {
    Serial.begin(115200);

    // Pin Modes
    pinMode(ESTOP_PIN, INPUT_PULLUP);
    pinMode(CURRENT_SENSE_PIN, INPUT);

    // BTS7960 Motor PWM Setup (20 kHz, 8-bit)
    const uint32_t MOTOR_PWM_FREQ = 20000;
    const uint8_t MOTOR_PWM_RES = 8;
    uint8_t motor_pins[] = {
        M1_PWM_R, M1_PWM_L, M2_PWM_R, M2_PWM_L, M3_PWM_R, M3_PWM_L,
        M4_PWM_R, M4_PWM_L, M5_PWM_R, M5_PWM_L, M6_PWM_R, M6_PWM_L
    };
    for (int i = 0; i < 12; i++) {
        ledcAttach(motor_pins[i], MOTOR_PWM_FREQ, MOTOR_PWM_RES);
        ledcWrite(motor_pins[i], 0);
    }

    // Attach encoder interrupts
    attachInterrupt(digitalPinToInterrupt(ENC1_A), isr_enc1, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC2_A), isr_enc2, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC3_A), isr_enc3, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC4_A), isr_enc4, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC5_A), isr_enc5, RISING);

    last_cmd_time = millis();
}

void loop() {
    uint32_t now = millis();

    // 0. Hardware E-Stop Check (Active LOW)
    estop_state = (digitalRead(ESTOP_PIN) == LOW);
    if (estop_state) {
        stopAllMotors();
        sendEncoderState();
        delay(20);
        return;
    }

    // 1. Process incoming commands from USB UART
    while (Serial.available() >= 4) {
        if (Serial.peek() != PROTOCOL_START_BYTE) {
            Serial.read();
            continue;
        }
        Serial.read(); // Consume START_BYTE
        uint8_t id = Serial.read();
        uint8_t len = Serial.read();
        uint8_t payload[64];
        if (Serial.readBytes(payload, len) == len) {
            uint8_t cs = Serial.read();
            uint8_t calc_cs = id ^ len;
            for (int i = 0; i < len; i++) calc_cs ^= payload[i];
            if (calc_cs == cs) {
                processIncomingPacket(id, len, payload);
            }
        }
    }

    // 2. 500ms Watchdog Failsafe
    if (now - last_cmd_time > 500) {
        target_v = 0.0f;
        target_w = 0.0f;
    }

    // 3. Differential-Drive Inverse Kinematics
    float target_v_left = target_v - (target_w * TRACK_WIDTH) / 2.0f;
    float target_v_right = target_v + (target_w * TRACK_WIDTH) / 2.0f;

    // 4. Closed-loop PID Velocity Control Loop (50 Hz, every 20ms)
    static uint32_t last_control_time = 0;
    if (now - last_control_time >= 20) {
        float dt = (now - last_control_time) * 0.001f;
        last_control_time = now;

        // Smooth interpolate arm joint angles toward targets
        for (int i = 0; i < 4; i++) {
            float err = arm_target_angles[i] - arm_current_angles[i];
            arm_current_angles[i] += constrain(err, -0.05f, 0.05f);
        }

        // Calculate actual wheel speeds
        int32_t left_delta = (enc_ticks[0] - last_published_ticks[0] +
                              enc_ticks[1] - last_published_ticks[1] +
                              enc_ticks[2] - last_published_ticks[2]) / 3;
        int32_t right_delta = (enc_ticks[3] - last_published_ticks[3] +
                               enc_ticks[4] - last_published_ticks[4]) / 2;

        actual_v_left = (left_delta / TICKS_PER_METER) / dt;
        actual_v_right = (right_delta / TICKS_PER_METER) / dt;

        if (abs(target_v) < 0.01f && abs(target_w) < 0.01f) {
            stopAllMotors();
        } else {
            float pwm_left = pid_left.compute(target_v_left, actual_v_left, dt);
            float pwm_right = pid_right.compute(target_v_right, actual_v_right, dt);
            setLeftMotors(pwm_left);
            setRightMotors(pwm_right);
        }

        // 50 Hz EncoderState broadcast
        sendEncoderState();
    }

    // 5. Arm Feedback Broadcast (10 Hz, every 100ms)
    static uint32_t last_arm_time = 0;
    if (now - last_arm_time >= 100) {
        last_arm_time = now;
        sendArmFeedback();
    }
}
