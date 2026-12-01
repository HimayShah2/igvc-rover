// MicoLink parser for the MicoAir MTF-02P optical-flow + ToF sensor (same protocol as the MTF-01).
// Source: https://micoair.com/docs/decoding-micolink-messages-from-mtf-01/ (page updated 2024-07-03).
// No Arduino dependency (host-testable with g++), no dynamic allocation, one fixed 70-byte buffer.
//
// Frame: [0xEF] [dev_id] [sys_id] [msg_id] [seq] [len <= 64] [payload x len] [checksum]
//   checksum = uint8 sum of every byte from the head to the last payload byte (len + 6 bytes), mod 256.
// Only msg 0x51 RANGE_SENSOR (20-byte payload) is used here. The page does not state the byte order; the C memcpy into a packed
// struct implies little-endian, which is what the AVR and the host both are (UNVERIFIED on the real sensor: check on the bench).
#pragma once
#include <stdint.h>
#include <string.h>

namespace micolink {

constexpr uint8_t HEAD = 0xEF;
constexpr uint8_t MSG_RANGE_SENSOR = 0x51;
constexpr uint8_t RANGE_PAYLOAD_LEN = 20;
constexpr uint8_t MAX_PAYLOAD = 64;
constexpr uint8_t HEADER_LEN = 6;   // head, dev_id, sys_id, msg_id, seq, len

// Decoded fields of msg 0x51 that the Pi needs (flow_vel in cm/s at 1 m height, distance in mm; 0 mm = invalid, minimum valid 10).
struct RangeSample {
    uint32_t time_ms;
    uint32_t distance_mm;
    uint8_t strength;
    uint8_t precision;
    uint8_t dis_status;
    int16_t flow_vel_x;
    int16_t flow_vel_y;
    uint8_t flow_quality;
    uint8_t flow_status;
};

inline uint16_t rd16(const uint8_t* p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
inline uint32_t rd32(const uint8_t* p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

// Decodes a 20-byte RANGE_SENSOR payload (explicit byte reads: no struct padding or alignment assumptions).
inline void decodeRange(const uint8_t* p, RangeSample* s) {
    s->time_ms      = rd32(p);
    s->distance_mm  = rd32(p + 4);
    s->strength     = p[8];
    s->precision    = p[9];
    s->dis_status   = p[10];
    // p[11] reserved
    s->flow_vel_x   = (int16_t)rd16(p + 12);
    s->flow_vel_y   = (int16_t)rd16(p + 14);
    s->flow_quality = p[16];
    s->flow_status  = p[17];
    // p[18..19] reserved
}

// Byte-at-a-time state machine. Bad checksum or impossible length: drop to HUNT and wait for the next head byte (the sensor
// streams continuously, so the next frame resynchronises; no rescan buffer is needed).
class Parser {
public:
    // Feed one byte. Returns true when a frame with a valid checksum just completed (read msgId/len/payload before the next feed).
    bool feed(uint8_t b) {
        switch (state_) {
        case HUNT:
            if (b == HEAD) { sum_ = b; n_ = 0; state_ = HEADER; }
            break;
        case HEADER:
            hdr_[n_++] = b;                  // dev_id, sys_id, msg_id, seq, len
            sum_ = (uint8_t)(sum_ + b);
            if (n_ == 5) {
                if (hdr_[4] > MAX_PAYLOAD) { state_ = HUNT; break; }
                n_ = 0;
                state_ = hdr_[4] == 0 ? CHECK : PAYLOAD;
            }
            break;
        case PAYLOAD:
            buf_[n_++] = b;
            sum_ = (uint8_t)(sum_ + b);
            if (n_ == hdr_[4]) state_ = CHECK;
            break;
        case CHECK:
            state_ = HUNT;
            return b == sum_;
        }
        return false;
    }
    uint8_t msgId() const { return hdr_[2]; }
    uint8_t len() const { return hdr_[4]; }
    const uint8_t* payload() const { return buf_; }

private:
    enum State : uint8_t { HUNT, HEADER, PAYLOAD, CHECK };
    State state_ = HUNT;
    uint8_t hdr_[5] = {0, 0, 0, 0, 0};
    uint8_t buf_[MAX_PAYLOAD];
    uint8_t n_ = 0;
    uint8_t sum_ = 0;
};

// Payload of the 0x04 frame sent to the Pi (little-endian, 12 bytes). Layout is mirrored in micolink_flow.py.
struct __attribute__((packed)) FlowPacket {
    uint32_t distance_mm;
    int16_t flow_vel_x;
    int16_t flow_vel_y;
    uint8_t flow_quality;
    uint8_t flow_status;
    uint8_t dis_status;
    uint8_t strength;
};
static_assert(sizeof(FlowPacket) == 12, "0x04 payload must be 12 bytes");

inline void toPacket(const RangeSample& s, FlowPacket* o) {
    o->distance_mm = s.distance_mm;
    o->flow_vel_x = s.flow_vel_x;
    o->flow_vel_y = s.flow_vel_y;
    o->flow_quality = s.flow_quality;
    o->flow_status = s.flow_status;
    o->dis_status = s.dis_status;
    o->strength = s.strength;
}

}  // namespace micolink
