// 0xAA frame layer shared by the firmware and the host-side test (no Arduino dependencies, no dynamic allocation).
// Frame: [0xAA] [MSG_ID] [LEN] [PAYLOAD x LEN] [CHECKSUM = MSG_ID ^ LEN ^ payload bytes]. Same rules as docs/esp32_protocol.md.
#pragma once
#include <stdint.h>
#include <string.h>

namespace proto {

constexpr uint8_t START = 0xAA;

inline uint8_t checksum(uint8_t id, uint8_t len, const uint8_t* p) {
    uint8_t cs = id ^ len;
    for (uint8_t i = 0; i < len; i++) cs ^= p[i];
    return cs;
}

// Writes one frame into out (needs len + 4 bytes). Returns the frame length.
inline uint8_t build(uint8_t* out, uint8_t id, const void* payload, uint8_t len) {
    const uint8_t* p = static_cast<const uint8_t*>(payload);
    out[0] = START; out[1] = id; out[2] = len;
    for (uint8_t i = 0; i < len; i++) out[3 + i] = p[i];
    out[3 + len] = checksum(id, len, p);
    return (uint8_t)(len + 4);
}

// Byte-at-a-time parser that RESYNCHRONISES the way the Python bridge does: on a bad checksum, an impossible length or a stray
// start byte it drops ONE byte and rescans what it already holds, so a good frame behind noise is never swallowed.
template <uint8_t MAX_PAYLOAD>
class Parser {
public:
    // Returns true when a valid frame has just completed; read it with id(), len(), payload() before the next feed().
    bool feed(uint8_t b) {
        if (ready_) consume();
        buf_[n_++] = b;
        return scan();
    }
    uint8_t id() const { return buf_[1]; }
    uint8_t len() const { return buf_[2]; }
    const uint8_t* payload() const { return buf_ + 3; }

private:
    static constexpr uint8_t CAP = MAX_PAYLOAD + 4;
    uint8_t buf_[CAP];
    uint8_t n_ = 0;
    bool ready_ = false;

    void drop(uint8_t k) { n_ -= k; memmove(buf_, buf_ + k, n_); }
    void consume() { drop((uint8_t)(buf_[2] + 4)); ready_ = false; }

    bool scan() {
        while (n_ > 0) {
            if (buf_[0] != START) { drop(1); continue; }
            if (n_ < 3) return false;
            uint8_t len = buf_[2];
            if (len > MAX_PAYLOAD) { drop(1); continue; }
            if (n_ < (uint8_t)(len + 4)) return false;
            if (checksum(buf_[1], len, buf_ + 3) == buf_[3 + len]) { ready_ = true; return true; }
            drop(1);
        }
        return false;
    }
};

}  // namespace proto
