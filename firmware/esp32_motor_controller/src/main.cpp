#include <Arduino.h>
#include "config.h"

// Encoder tick accumulation
volatile int32_t enc_ticks[6] = {0, 0, 0, 0, 0, 0};
volatile int32_t last_published_ticks[6] = {0, 0, 0, 0, 0, 0};
uint32_t seq_counter = 0;
uint32_t last_cmd_time = 0;
bool estop_state = false;

// Command velocities
float target_v = 0.0;
float target_w = 0.0;

// Encoder ISRs
void IRAM_ATTR isr_enc1() { enc_ticks[0]++; }
void IRAM_ATTR isr_enc2() { enc_ticks[1]++; }
void IRAM_ATTR isr_enc3() { enc_ticks[2]++; }
void IRAM_ATTR isr_enc4() { enc_ticks[3]++; }
void IRAM_ATTR isr_enc5() { enc_ticks[4]++; }
void IRAM_ATTR isr_enc6() { enc_ticks[5]++; }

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

void processIncomingPacket(uint8_t id, uint8_t len, uint8_t* payload) {
    if (id == MSG_CMD_VEL && len == 8) {
        memcpy(&target_v, &payload[0], 4);
        memcpy(&target_w, &payload[4], 4);
        last_cmd_time = millis();
    }
}

void setup() {
    Serial.begin(115200);

    // Attach encoder interrupts
    attachInterrupt(digitalPinToInterrupt(ENC1_A), isr_enc1, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC2_A), isr_enc2, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC3_A), isr_enc3, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC4_A), isr_enc4, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC5_A), isr_enc5, RISING);
    attachInterrupt(digitalPinToInterrupt(ENC6_A), isr_enc6, RISING);

    last_cmd_time = millis();
}

void loop() {
    // 1. Process incoming commands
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

    // 2. Failsafe: Stop motors if no command in 500ms
    if (millis() - last_cmd_time > 500) {
        target_v = 0.0;
        target_w = 0.0;
    }

    // 3. Publish encoder feedback at 50 Hz (every 20 ms)
    static uint32_t last_pub = 0;
    if (millis() - last_pub >= 20) {
        last_pub = millis();
        sendEncoderState();
    }
}
