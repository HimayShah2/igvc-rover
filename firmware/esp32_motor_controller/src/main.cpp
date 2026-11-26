#include <Arduino.h>
#include "config.h"

// ================= SPINLOCK / CRITICAL SECTION =================
portMUX_TYPE encMux = portMUX_INITIALIZER_UNLOCKED;

// ================= PID VELOCITY CONTROLLER =================
struct VelocityPID {
    float kp = 2.10f;
    float ki = 0.25f;
    float kd = 0.08f;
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

// Encoder tick accumulation (quadrature direction aware)
volatile int32_t enc_ticks[6] = {0, 0, 0, 0, 0, 0};
int32_t last_published_ticks[6] = {0, 0, 0, 0, 0, 0};

uint32_t seq_counter = 0;
uint32_t last_cmd_time = 0;
bool estop_state = false;

// Target linear and angular velocities from RPi
float target_v = 0.0f;
float target_w = 0.0f;

// Measured linear speeds (m/s)
float actual_v_left = 0.0f;
float actual_v_right = 0.0f;

// ================= BIDIRECTIONAL QUADRATURE ISRs =================
// Increment on forward rotation; decrement on reverse rotation
void IRAM_ATTR isr_enc1() {
    portENTER_CRITICAL_ISR(&encMux);
    if (digitalRead(ENC1_B) == LOW) enc_ticks[0] = enc_ticks[0] + 1; else enc_ticks[0] = enc_ticks[0] - 1;
    portEXIT_CRITICAL_ISR(&encMux);
}

void IRAM_ATTR isr_enc2() {
    portENTER_CRITICAL_ISR(&encMux);
    if (digitalRead(ENC2_B) == LOW) enc_ticks[1] = enc_ticks[1] + 1; else enc_ticks[1] = enc_ticks[1] - 1;
    portEXIT_CRITICAL_ISR(&encMux);
}

void IRAM_ATTR isr_enc3() {
    portENTER_CRITICAL_ISR(&encMux);
    if (digitalRead(ENC3_B) == LOW) enc_ticks[2] = enc_ticks[2] + 1; else enc_ticks[2] = enc_ticks[2] - 1;
    portEXIT_CRITICAL_ISR(&encMux);
}

void IRAM_ATTR isr_enc4() {
    portENTER_CRITICAL_ISR(&encMux);
    if (digitalRead(ENC4_B) == LOW) enc_ticks[3] = enc_ticks[3] + 1; else enc_ticks[3] = enc_ticks[3] - 1;
    portEXIT_CRITICAL_ISR(&encMux);
}

void IRAM_ATTR isr_enc5() {
    portENTER_CRITICAL_ISR(&encMux);
    if (digitalRead(ENC5_B) == LOW) enc_ticks[4] = enc_ticks[4] + 1; else enc_ticks[4] = enc_ticks[4] - 1;
    portEXIT_CRITICAL_ISR(&encMux);
}

void IRAM_ATTR isr_enc6() {
    portENTER_CRITICAL_ISR(&encMux);
    if (digitalRead(ENC6_B) == LOW) enc_ticks[5] = enc_ticks[5] + 1; else enc_ticks[5] = enc_ticks[5] - 1;
    portEXIT_CRITICAL_ISR(&encMux);
}

// ================= MOTOR DRIVE HELPERS (BTS7960 H-Bridge) =================
// 20 kHz LEDC PWM with interlocking (R and L PWM never high simultaneously)
void setLeftMotors(float pwm) {
    int duty = constrain((int)abs(pwm), 0, 255);
    if (pwm > 0.0f) {
        ledcWrite(M1_PWM_R, duty); ledcWrite(M1_PWM_L, 0);
        ledcWrite(M2_PWM_R, duty); ledcWrite(M2_PWM_L, 0);
        ledcWrite(M3_PWM_R, duty); ledcWrite(M3_PWM_L, 0);
    } else if (pwm < 0.0f) {
        ledcWrite(M1_PWM_R, 0); ledcWrite(M1_PWM_L, duty);
        ledcWrite(M2_PWM_R, 0); ledcWrite(M2_PWM_L, duty);
        ledcWrite(M3_PWM_R, 0); ledcWrite(M3_PWM_L, duty);
    } else {
        ledcWrite(M1_PWM_R, 0); ledcWrite(M1_PWM_L, 0);
        ledcWrite(M2_PWM_R, 0); ledcWrite(M2_PWM_L, 0);
        ledcWrite(M3_PWM_R, 0); ledcWrite(M3_PWM_L, 0);
    }
}

void setRightMotors(float pwm) {
    int duty = constrain((int)abs(pwm), 0, 255);
    if (pwm > 0.0f) {
        ledcWrite(M4_PWM_R, duty); ledcWrite(M4_PWM_L, 0);
        ledcWrite(M5_PWM_R, duty); ledcWrite(M5_PWM_L, 0);
    } else if (pwm < 0.0f) {
        ledcWrite(M4_PWM_R, 0); ledcWrite(M4_PWM_L, duty);
        ledcWrite(M5_PWM_R, 0); ledcWrite(M5_PWM_L, duty);
    } else {
        ledcWrite(M4_PWM_R, 0); ledcWrite(M4_PWM_L, 0);
        ledcWrite(M5_PWM_R, 0); ledcWrite(M5_PWM_L, 0);
    }
}

void stopAllMotors() {
    setLeftMotors(0.0f);
    setRightMotors(0.0f);
    pid_left.reset();
    pid_right.reset();
}

// ================= PACKET TRANSMISSION =================
// Sends Message 0x01: EncoderState (50 Hz, 29 bytes payload)
void sendEncoderState() {
    int32_t current_ticks[6];
    portENTER_CRITICAL(&encMux);
    for (int i = 0; i < 6; i++) {
        current_ticks[i] = enc_ticks[i];
    }
    portEXIT_CRITICAL(&encMux);

    int32_t deltas[6];
    for (int i = 0; i < 6; i++) {
        deltas[i] = current_ticks[i] - last_published_ticks[i];
        last_published_ticks[i] = current_ticks[i];
    }

    // Payload: 6x int32 deltas (24B) + uint32 seq (4B) + uint8 estop (1B) = 29B
    uint8_t payload[29];
    memcpy(&payload[0], deltas, 24);
    memcpy(&payload[24], &seq_counter, 4);
    payload[28] = estop_state ? 1 : 0;
    seq_counter++;

    uint8_t len = sizeof(payload);
    uint8_t cs = MSG_ENCODER_STATE ^ len;
    for (int i = 0; i < len; i++) cs ^= payload[i];

    Serial.write(PROTOCOL_START_BYTE);
    Serial.write(MSG_ENCODER_STATE);
    Serial.write(len);
    Serial.write(payload, len);
    Serial.write(cs);
}

// ================= PACKET PROCESSING =================
void processIncomingPacket(uint8_t id, uint8_t len, const uint8_t* payload) {
    if (id == MSG_CMD_VEL && len == 8) {
        memcpy(&target_v, &payload[0], 4);
        memcpy(&target_w, &payload[4], 4);
        last_cmd_time = millis();
    }
}

void parseSerialPackets() {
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
                if (b == PROTOCOL_START_BYTE) {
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
                if (b == rx_cs) {
                    processIncomingPacket(rx_id, rx_len, rx_payload);
                }
                break;
        }
    }
}

void setup() {
    Serial.begin(115200);

    // E-Stop pin mode (GPIO 39 is input-only with no internal pull-up; uses external 10k pull-up)
    pinMode(ESTOP_PIN, INPUT);

    // BTS7960 Motor PWM Setup (20 kHz, 8-bit LEDC per Arduino ESP32 Core 3.x)
    const uint32_t MOTOR_PWM_FREQ = 20000;
    const uint8_t MOTOR_PWM_RES = 8;
    const uint8_t motor_pins[10] = {
        M1_PWM_R, M1_PWM_L, M2_PWM_R, M2_PWM_L, M3_PWM_R, M3_PWM_L,
        M4_PWM_R, M4_PWM_L, M5_PWM_R, M5_PWM_L
    };

    for (int i = 0; i < 10; i++) {
        ledcAttach(motor_pins[i], MOTOR_PWM_FREQ, MOTOR_PWM_RES);
        ledcWrite(motor_pins[i], 0);
    }

    // Encoder pins setup
    pinMode(ENC1_A, INPUT); pinMode(ENC1_B, INPUT);
    pinMode(ENC2_A, INPUT_PULLUP); pinMode(ENC2_B, INPUT_PULLUP);
    pinMode(ENC3_A, INPUT_PULLUP); pinMode(ENC3_B, INPUT_PULLUP);
    pinMode(ENC4_A, INPUT_PULLUP); pinMode(ENC4_B, INPUT_PULLUP);
    pinMode(ENC5_A, INPUT_PULLUP); pinMode(ENC5_B, INPUT_PULLUP);
    pinMode(ENC6_A, INPUT); pinMode(ENC6_B, INPUT_PULLUP);

    // Attach all 6 encoder interrupts
    attachInterrupt(digitalPinToInterrupt(ENC1_A), isr_enc1, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC2_A), isr_enc2, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC3_A), isr_enc3, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC4_A), isr_enc4, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC5_A), isr_enc5, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC6_A), isr_enc6, RISING);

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
    parseSerialPackets();

    // 2. 500ms Watchdog Failsafe (AGENTS.md Section 5)
    if (now - last_cmd_time > WATCHDOG_TIMEOUT_MS) {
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

        // Compute actual speeds from left and right tick deltas
        int32_t current_ticks[6];
        portENTER_CRITICAL(&encMux);
        for (int i = 0; i < 6; i++) current_ticks[i] = enc_ticks[i];
        portEXIT_CRITICAL(&encMux);

        static int32_t prev_control_ticks[6] = {0, 0, 0, 0, 0, 0};
        int32_t d_left = ((current_ticks[0] - prev_control_ticks[0]) +
                          (current_ticks[1] - prev_control_ticks[1]) +
                          (current_ticks[2] - prev_control_ticks[2])) / 3;
        int32_t d_right = ((current_ticks[3] - prev_control_ticks[3]) +
                           (current_ticks[4] - prev_control_ticks[4]) +
                           (current_ticks[5] - prev_control_ticks[5])) / 3;
        for (int i = 0; i < 6; i++) prev_control_ticks[i] = current_ticks[i];

        if (dt > 0.0f) {
            actual_v_left = (d_left / TICKS_PER_METER) / dt;
            actual_v_right = (d_right / TICKS_PER_METER) / dt;
        }

        // Compute closed-loop PWM
        float pwm_left = 0.0f;
        float pwm_right = 0.0f;

        if (abs(target_v_left) > 0.01f) {
            pwm_left = pid_left.compute(target_v_left, actual_v_left, dt);
        } else {
            pid_left.reset();
        }

        if (abs(target_v_right) > 0.01f) {
            pwm_right = pid_right.compute(target_v_right, actual_v_right, dt);
        } else {
            pid_right.reset();
        }

        // Apply PWM to BTS7960 drivers
        setLeftMotors(pwm_left);
        setRightMotors(pwm_right);

        // Send 50 Hz telemetry packet
        sendEncoderState();
    }

    delay(2);  // Short yield to FreeRTOS scheduler
}
