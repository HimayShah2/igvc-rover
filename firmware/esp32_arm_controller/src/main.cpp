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
    enum RxState { WAIT_START, WAIT_ID, WAIT_LEN, WAIT_PAYLOAD, WAIT_CS };
    static RxState rx_state = WAIT_START;
    static uint8_t rx_id = 0;
    static uint8_t rx_len = 0;
    static uint8_t rx_idx = 0;
    static uint8_t rx_cs = 0;
    static uint8_t rx_payload[64];

    while (Serial.available() > 0) {
        uint8_t b = static_cast<uint8_t>(Serial.read());
        switch (rx_state) {
            case WAIT_START:
                if (b == START_BYTE) {
                    rx_state = WAIT_ID;
                }
                break;
            case WAIT_ID:
                rx_id = b;
                rx_cs = b;
                rx_state = WAIT_LEN;
                break;
            case WAIT_LEN:
                rx_len = b;
                if (rx_len > sizeof(rx_payload)) {
                    rx_state = WAIT_START;
                } else {
                    rx_cs ^= rx_len;
                    rx_idx = 0;
                    rx_state = (rx_len == 0) ? WAIT_CS : WAIT_PAYLOAD;
                }
                break;
            case WAIT_PAYLOAD:
                rx_payload[rx_idx++] = b;
                rx_cs ^= b;
                if (rx_idx >= rx_len) {
                    rx_state = WAIT_CS;
                }
                break;
            case WAIT_CS:
                rx_state = WAIT_START;
                if (b == rx_cs && rx_id == MSG_ARM_CMD && rx_len >= 17) {
                    memcpy(&arm_target_angles[0], &rx_payload[0], 4);
                    memcpy(&arm_target_angles[1], &rx_payload[4], 4);
                    memcpy(&arm_target_angles[2], &rx_payload[8], 4);
                    memcpy(&arm_target_angles[3], &rx_payload[12], 4);
                    gripper_closed_target = (rx_payload[16] != 0);
                    last_cmd_time = millis();
                }
                break;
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

    uint32_t now = millis();
    // 500 ms /arm_cmd watchdog: halt ongoing joint slew safely if command stream stops
    if (now - last_cmd_time > WATCHDOG_TIMEOUT_MS) {
        for (int i = 0; i < 4; i++) {
            arm_target_angles[i] = arm_current_angles[i];
        }
    }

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
    if (now - last_feedback_time >= 100) {
        last_feedback_time = now;
        send_arm_feedback();
    }

    delay(20);  // 50 Hz loop rate
}
