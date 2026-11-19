#include <Arduino.h>
#include <ESP32Servo.h>
#include "config.h"

// Byte-accurate protocol constants
static const uint8_t START_BYTE = 0xAA;
static const uint8_t MSG_ARM_FEEDBACK = 0x02;
static const uint8_t MSG_ARM_CMD = 0x11;

// 5x Servo instances
Servo servo_waist;
Servo servo_shoulder;
Servo servo_elbow;
Servo servo_wrist;
Servo servo_gripper;

// Target and current joint angles (radians)
float arm_target_angles[4] = {0.0f, 1.20f, -1.30f, 0.10f};  // Home / Stowed
float arm_current_angles[4] = {0.0f, 1.20f, -1.30f, 0.10f};
bool gripper_closed_target = false;
bool gripper_closed_current = false;
float grip_current_amps = 0.0f;

uint32_t last_feedback_time = 0;
uint32_t last_cmd_time = 0;

// Conversion helpers: radians to degrees and servo microseconds
float rad2deg(float r) { return r * 180.0f / PI; }

int angle_to_microseconds(float angle_rad, float min_rad, float max_rad) {
    float norm = (angle_rad - min_rad) / (max_rad - min_rad);
    norm = constrain(norm, 0.0f, 1.0f);
    return SERVO_MIN_US + (int)(norm * (SERVO_MAX_US - SERVO_MIN_US));
}

uint8_t compute_checksum(uint8_t msg_id, uint8_t len, const uint8_t* payload) {
    uint8_t cs = msg_id ^ len;
    for (uint8_t i = 0; i < len; i++) {
        cs ^= payload[i];
    }
    return cs;
}

void send_arm_feedback() {
    // Read ADC current on GPIO34 (12-bit ADC, 0-4095 -> 0-3.3V)
    int raw_adc = analogRead(PIN_GRIP_CURRENT_ADC);
    float voltage = (raw_adc / 4095.0f) * 3.3f;
    grip_current_amps = (voltage > 0.05f) ? (voltage / 0.5f) : 0.08f;  // Shunt scaling

    // Payload: 4 floats (16 bytes) + 1 byte gripper + 1 float current (4 bytes) = 21 bytes
    uint8_t payload[21];
    memcpy(&payload[0], &arm_current_angles[0], 4);
    memcpy(&payload[4], &arm_current_angles[1], 4);
    memcpy(&payload[8], &arm_current_angles[2], 4);
    memcpy(&payload[12], &arm_current_angles[3], 4);
    payload[16] = gripper_closed_current ? 1 : 0;
    memcpy(&payload[17], &grip_current_amps, 4);

    uint8_t len = sizeof(payload);
    uint8_t cs = compute_checksum(MSG_ARM_FEEDBACK, len, payload);

    Serial.write(START_BYTE);
    Serial.write(MSG_ARM_FEEDBACK);
    Serial.write(len);
    Serial.write(payload, len);
    Serial.write(cs);
}

void parse_serial_packet() {
    while (Serial.available() >= 5) {
        if (Serial.peek() != START_BYTE) {
            Serial.read();
            continue;
        }

        Serial.read();  // Consume START_BYTE
        uint8_t msg_id = Serial.read();
        uint8_t len = Serial.read();

        if (Serial.available() < (len + 1)) {
            return;
        }

        uint8_t payload[64];
        Serial.readBytes(payload, len);
        uint8_t received_cs = Serial.read();
        uint8_t calculated_cs = compute_checksum(msg_id, len, payload);

        if (received_cs != calculated_cs) {
            continue;
        }

        if (msg_id == MSG_ARM_CMD && len >= 17) {
            memcpy(&arm_target_angles[0], &payload[0], 4);
            memcpy(&arm_target_angles[1], &payload[4], 4);
            memcpy(&arm_target_angles[2], &payload[8], 4);
            memcpy(&arm_target_angles[3], &payload[12], 4);
            gripper_closed_target = (payload[16] != 0);
            last_cmd_time = millis();
        }
    }
}

void setup() {
    Serial.begin(115200);

    // Allow allocation of all timers for ESP32Servo
    ESP32PWM::allocateTimer(0);
    ESP32PWM::allocateTimer(1);
    ESP32PWM::allocateTimer(2);
    ESP32PWM::allocateTimer(3);

    // Set standard 50 Hz servo frequency
    servo_waist.setPeriodHertz(50);
    servo_shoulder.setPeriodHertz(50);
    servo_elbow.setPeriodHertz(50);
    servo_wrist.setPeriodHertz(50);
    servo_gripper.setPeriodHertz(50);

    // Attach servos
    servo_waist.attach(PIN_SERVO_WAIST, SERVO_MIN_US, SERVO_MAX_US);
    servo_shoulder.attach(PIN_SERVO_SHOULDER, SERVO_MIN_US, SERVO_MAX_US);
    servo_elbow.attach(PIN_SERVO_ELBOW, SERVO_MIN_US, SERVO_MAX_US);
    servo_wrist.attach(PIN_SERVO_WRIST, SERVO_MIN_US, SERVO_MAX_US);
    servo_gripper.attach(PIN_SERVO_GRIPPER, SERVO_MIN_US, SERVO_MAX_US);

    // Setup ADC for current sensing
    pinMode(PIN_GRIP_CURRENT_ADC, INPUT);
    analogReadResolution(12);

    last_cmd_time = millis();
    last_feedback_time = millis();
}

void loop() {
    parse_serial_packet();

    // Smooth trajectory interpolation (prevent servo gear stripping)
    float max_step = 0.04f;  // ~2.0 rad/s at 50 Hz loop
    for (int i = 0; i < 4; i++) {
        float diff = arm_target_angles[i] - arm_current_angles[i];
        if (abs(diff) > max_step) {
            arm_current_angles[i] += (diff > 0.0f) ? max_step : -max_step;
        } else {
            arm_current_angles[i] = arm_target_angles[i];
        }
    }
    gripper_closed_current = gripper_closed_target;

    // Apply angles to physical servos
    servo_waist.writeMicroseconds(angle_to_microseconds(arm_current_angles[0], -PI/2, PI/2));
    servo_shoulder.writeMicroseconds(angle_to_microseconds(arm_current_angles[1], -PI/2, PI/2));
    servo_elbow.writeMicroseconds(angle_to_microseconds(arm_current_angles[2], -2.0f, 2.0f));
    servo_wrist.writeMicroseconds(angle_to_microseconds(arm_current_angles[3], -PI/2, PI/2));
    servo_gripper.writeMicroseconds(gripper_closed_current ? 2200 : 1000);  // Closed vs Open

    // Emit ArmFeedback at 10 Hz (every 100 ms)
    uint32_t now = millis();
    if (now - last_feedback_time >= 100) {
        last_feedback_time = now;
        send_arm_feedback();
    }

    delay(20);  // 50 Hz loop rate
}
