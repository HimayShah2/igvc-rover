// Arm servo ramp, waypoint queue and position ESTIMATE (owner decision 2026-12-23: the ramp and the estimate run on the Mega only).
// Pure C++ (no Arduino dependency, no dynamic allocation): the firmware uses it, and test/host_protocol.cpp drives the SAME code on the
// host so tests/test_arm_ramp.py can check the Python mirror (src/igvc_simulation/igvc_simulation/arm_ramp.py) step for step.
//
// The servos have no position feedback. Each 0x11 pose is a WAYPOINT. The Mega moves the servo pulses toward the active waypoint at
// a fixed rate per joint (integer fixed point, 1e-4 rad, remainder carried so an uneven loop period keeps the exact average rate).
// The ramp state IS the estimate: it is right as long as the ramp rate is below the loaded servo speed (owner measurement).
//
// Gripper: ramped in microseconds. Closing stops at a current stall (sensor fitted) or at the closed pulse after a dwell; then it
// BACKS OFF by GRIP_BACKOFF_US so the servo does not hold at full stall.
// Freeze (E-stop or Pi link lost): joints hold the current estimate, the queue is cleared, the gripper keeps its state (a carried
// payload is not dropped); only the gripper back-off may still run (it lowers the load).
#pragma once
#include <stdint.h>
#include <string.h>
#include <math.h>

namespace arm {

constexpr uint8_t N_JOINTS = 4;
constexpr uint8_t QUEUE_LEN = 3;          // pending waypoints after the active one (4 x 17 B of SRAM in all)

enum GripPhase : uint8_t { G_OPENING = 0, G_OPEN = 1, G_CLOSING = 2, G_DWELL = 3, G_HELD = 4 };

// 0x02 flags byte
constexpr uint8_t F_MOVING = 0x01, F_FROZEN_LINK = 0x02, F_FROZEN_ESTOP = 0x04, F_GRIP_CONTACT = 0x08, F_GRIP_HELD = 0x10,
                  F_CURRENT_VALID = 0x20, F_QUEUE_OVERFLOW = 0x40, F_CONFIG_RX = 0x80;

struct Waypoint { int32_t q[N_JOINTS]; uint8_t close; };

struct Config {
    uint16_t rate_mrad_s[N_JOINTS];
    uint16_t grip_rate_us_s;
    uint8_t grip_backoff_us;
    uint8_t grip_stall_ca;               // 0.05 A units
    uint8_t grip_dwell_10ms;
};

// float rad -> 1e-4 rad, rounded half away from zero (lroundf semantics, done by hand so host and AVR agree).
inline int32_t toQ4(float rad) {
    float s = rad * 10000.0f;
    return (int32_t)(s >= 0.0f ? s + 0.5f : s - 0.5f);
}

inline int32_t clamp32(int32_t v, int32_t lo, int32_t hi) { return v < lo ? lo : (v > hi ? hi : v); }

class Ramp {
public:
    Config cfg;
    int32_t pos[N_JOINTS];                // the estimate (1e-4 rad)
    int16_t grip_us;                      // gripper pulse estimate
    Waypoint active;
    bool active_done;
    uint8_t wp_seq;                       // waypoints reached (mod 256)
    uint8_t grip_phase;
    bool grip_contact, overflow, config_rx;

    void init(const int32_t* start_q4, const int32_t* lo, const int32_t* hi, const Config& c,
              int16_t open_us, int16_t close_us) {
        memcpy(lo_, lo, sizeof(lo_)); memcpy(hi_, hi, sizeof(hi_));
        cfg = c; open_us_ = open_us; close_us_ = close_us;
        for (uint8_t i = 0; i < N_JOINTS; i++) { pos[i] = clamp32(start_q4[i], lo_[i], hi_[i]); rem_[i] = 0; active.q[i] = pos[i]; }
        // Power-up: the gripper is CLOSED (stow pose = closed fingers out of the camera view) and already backed off.
        int8_t sg = close_us_ >= open_us_ ? 1 : -1;
        grip_us = (int16_t)(close_us_ - sg * cfg.grip_backoff_us);
        grip_phase = G_HELD; active.close = 1;
        grip_rem_ = 0; grip_ms_ = 0; stall_ms_ = 0;
        active_done = true; n_pending_ = 0; wp_seq = 0;
        grip_contact = overflow = config_rx = false;
        frozen_ = false;
        last_rx_ = active;
    }

    // 0x13 payload (13 bytes, little-endian). Returns false (config unchanged) on an out-of-range value.
    bool configure(const uint8_t* p) {
        Config c;
        for (uint8_t i = 0; i < N_JOINTS; i++) c.rate_mrad_s[i] = (uint16_t)(p[2 * i] | (p[2 * i + 1] << 8));
        c.grip_rate_us_s = (uint16_t)(p[8] | (p[9] << 8));
        c.grip_backoff_us = p[10]; c.grip_stall_ca = p[11]; c.grip_dwell_10ms = p[12];
        for (uint8_t i = 0; i < N_JOINTS; i++) if (c.rate_mrad_s[i] < 50 || c.rate_mrad_s[i] > 6000) return false;
        if (c.grip_rate_us_s < 100 || c.grip_rate_us_s > 10000) return false;
        cfg = c; config_rx = true;
        return true;
    }

    // One 0x11 pose. A repeat of the last received pose is ignored (the Pi streams its command). Returns true if queued.
    bool command(const float* q, bool close) {
        if (frozen_) return false;
        Waypoint w;
        for (uint8_t i = 0; i < N_JOINTS; i++) w.q[i] = clamp32(toQ4(q[i]), lo_[i], hi_[i]);
        w.close = close ? 1 : 0;
        if (same(w, last_rx_)) return false;
        last_rx_ = w;
        if (active_done && n_pending_ == 0) { activate(w); return true; }
        if (n_pending_ < QUEUE_LEN) { pending_[n_pending_++] = w; return true; }
        pending_[QUEUE_LEN - 1] = w;           // full: the newest pose replaces the last pending one
        overflow = true;
        return true;
    }

    // E-stop / link loss. Entering the freeze: joints hold the estimate, the queue is dropped.
    void setFrozen(bool f) {
        if (f && !frozen_) {
            for (uint8_t i = 0; i < N_JOINTS; i++) { active.q[i] = pos[i]; rem_[i] = 0; }
            active.close = (grip_phase >= G_CLOSING) ? 1 : 0;
            active_done = true; n_pending_ = 0;
            last_rx_ = active;
            last_rx_.close = 2;                // never equal to a real command: the first pose after the freeze is always accepted
        }
        frozen_ = f;
    }
    bool frozen() const { return frozen_; }
    uint8_t pending() const { return n_pending_; }

    // Advance by dt_ms. grip_ca = grip current in 0.05 A units, or -1 when no current sensor is fitted.
    void step(uint16_t dt_ms, int16_t grip_ca) {
        if (dt_ms > 100) dt_ms = 100;
        if (!frozen_) {
            for (uint8_t i = 0; i < N_JOINTS; i++) {
                int32_t d = active.q[i] - pos[i];
                if (d == 0) { rem_[i] = 0; continue; }
                uint32_t num = (uint32_t)cfg.rate_mrad_s[i] * dt_ms + rem_[i];
                int32_t st = (int32_t)(num / 100u);
                rem_[i] = (uint16_t)(num % 100u);
                if (d > 0) pos[i] = (d > st) ? pos[i] + st : active.q[i];
                else pos[i] = (-d > st) ? pos[i] - st : active.q[i];
                if (pos[i] == active.q[i]) rem_[i] = 0;
            }
        }
        stepGripper(dt_ms, grip_ca);
        if (!frozen_ && !active_done && atTarget() && gripSettled()) { active_done = true; wp_seq++; }
        if (!frozen_ && active_done && n_pending_ > 0) {
            Waypoint w = pending_[0];
            for (uint8_t k = 1; k < n_pending_; k++) pending_[k - 1] = pending_[k];
            n_pending_--;
            activate(w);
        }
    }

    bool gripClosedState() const { return grip_phase == G_HELD; }
    bool moving() const { return !active_done; }

    // Servo pulse for joint i (calibration from geometry_gen.h passed in), clamped to [lo_us, hi_us].
    static int16_t pulse(int32_t q4, int16_t zero_us, int8_t dir, float us_per_rad, int16_t lo_us, int16_t hi_us) {
        float us = (float)zero_us + (float)dir * ((float)q4 * 1e-4f) * us_per_rad;
        int32_t u = (int32_t)(us >= 0.0f ? us + 0.5f : us - 0.5f);
        return (int16_t)clamp32(u, lo_us, hi_us);
    }

private:
    int32_t lo_[N_JOINTS], hi_[N_JOINTS];
    uint16_t rem_[N_JOINTS];
    int16_t open_us_, close_us_;
    uint16_t grip_rem_;
    uint16_t grip_ms_, stall_ms_;
    Waypoint pending_[QUEUE_LEN];
    uint8_t n_pending_;
    Waypoint last_rx_;
    bool frozen_;

    static bool same(const Waypoint& a, const Waypoint& b) {
        if (a.close != b.close) return false;
        for (uint8_t i = 0; i < N_JOINTS; i++) if (a.q[i] != b.q[i]) return false;
        return true;
    }
    bool atTarget() const {
        for (uint8_t i = 0; i < N_JOINTS; i++) if (pos[i] != active.q[i]) return false;
        return true;
    }
    bool gripSettled() const { return active.close ? grip_phase == G_HELD : grip_phase == G_OPEN; }

    void activate(const Waypoint& w) {
        active = w; active_done = false;
        for (uint8_t i = 0; i < N_JOINTS; i++) rem_[i] = 0;
        if (w.close && (grip_phase == G_OPENING || grip_phase == G_OPEN)) {
            grip_phase = G_CLOSING; grip_contact = false; grip_rem_ = 0; stall_ms_ = 0; grip_ms_ = 0;
        } else if (!w.close && grip_phase >= G_CLOSING) {
            grip_phase = G_OPENING; grip_contact = false; grip_rem_ = 0;
        }
    }

    void stepGripper(uint16_t dt_ms, int16_t grip_ca) {
        int8_t sg = close_us_ >= open_us_ ? 1 : -1;         // direction of closing in us
        uint16_t dwell_ms = (uint16_t)cfg.grip_dwell_10ms * 10u;
        if (grip_phase == G_DWELL) {                          // allowed while frozen: the back-off only lowers the squeeze
            grip_ms_ = (uint16_t)(grip_ms_ + dt_ms);
            if (grip_ms_ >= dwell_ms) { grip_us = (int16_t)(grip_us - sg * cfg.grip_backoff_us); grip_phase = G_HELD; }
            return;
        }
        if (frozen_) return;
        if (grip_phase != G_CLOSING && grip_phase != G_OPENING) return;
        int16_t goal = (grip_phase == G_CLOSING) ? close_us_ : open_us_;
        uint32_t num = (uint32_t)cfg.grip_rate_us_s * dt_ms + grip_rem_;
        int16_t st = (int16_t)(num / 1000u);
        grip_rem_ = (uint16_t)(num % 1000u);
        int16_t d = (int16_t)(goal - grip_us);
        if (d > 0) grip_us = (d > st) ? (int16_t)(grip_us + st) : goal;
        else if (d < 0) grip_us = (-d > st) ? (int16_t)(grip_us - st) : goal;
        if (grip_phase == G_CLOSING) {
            if (grip_ca >= 0 && grip_ca >= (int16_t)cfg.grip_stall_ca) stall_ms_ = (uint16_t)(stall_ms_ + dt_ms);
            else stall_ms_ = 0;
            if (grip_ca >= 0 && stall_ms_ >= dwell_ms) {     // contact: the fingers stopped on the object -> back off at once
                grip_contact = true;
                grip_us = (int16_t)(grip_us - sg * cfg.grip_backoff_us);
                grip_phase = G_HELD;
            } else if (grip_us == goal) {
                grip_phase = G_DWELL; grip_ms_ = 0;
            }
        } else if (grip_us == goal) {
            grip_phase = G_OPEN;
        }
    }
};

}  // namespace arm
