// Host-side driver for include/protocol.h (built with g++, run by tests/test_mega_firmware_protocol.py).
//   host_protocol parse           : raw bytes on stdin -> one line "id len hex" per valid frame accepted
//   host_protocol micolink        : raw MicoLink bytes on stdin -> one line "msg len payloadhex flowpacket" per valid frame
//                                   (flowpacket = the 12-byte 0x04 payload the firmware would forward, or '-' if not a 0x51/20 frame)
//   host_protocol build <id> <hex>: prints the frame the firmware would send, as hex
//   host_protocol arm             : drives include/arm_ramp.h with a script on stdin, one state line per "step":
//       cmd <f32hex x4> <close>   (float32 bit patterns, as the 0x11 payload carries them)
//       step <dt_ms> <grip_ca>    -> "pos0 pos1 pos2 pos3 grip_us phase done wp_seq pending contact overflow"
//       freeze <0|1>   config <13-byte hex>   (config prints "cfg 1" or "cfg 0")
//       pulse <q4> <joint>        -> servo pulse in us for that joint (geometry_gen.h calibration)
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "../include/protocol.h"
#include "../include/micolink.h"
#include "../include/geometry_gen.h"
#include "../include/arm_ramp.h"

int main(int argc, char** argv) {
    if (argc >= 2 && !strcmp(argv[1], "parse")) {
        proto::Parser<24> parser;                        // same MAX_PAYLOAD as the firmware
        int c;
        while ((c = getchar()) != EOF) {
            if (parser.feed((uint8_t)c)) {
                printf("%u %u ", parser.id(), parser.len());
                for (uint8_t i = 0; i < parser.len(); i++) printf("%02x", parser.payload()[i]);
                printf("\n");
            }
        }
        return 0;
    }
    if (argc >= 2 && !strcmp(argv[1], "micolink")) {
        micolink::Parser parser;                         // same class as the firmware
        int c;
        while ((c = getchar()) != EOF) {
            if (!parser.feed((uint8_t)c)) continue;
            printf("%u %u ", parser.msgId(), parser.len());
            for (uint8_t i = 0; i < parser.len(); i++) printf("%02x", parser.payload()[i]);
            printf(" ");
            if (parser.msgId() == micolink::MSG_RANGE_SENSOR && parser.len() == micolink::RANGE_PAYLOAD_LEN) {
                micolink::RangeSample s;
                micolink::FlowPacket fp;
                micolink::decodeRange(parser.payload(), &s);
                micolink::toPacket(s, &fp);
                const uint8_t* b = reinterpret_cast<const uint8_t*>(&fp);   // host is little-endian, like the AVR
                for (size_t i = 0; i < sizeof(fp); i++) printf("%02x", b[i]);
            } else {
                printf("-");
            }
            printf("\n");
        }
        return 0;
    }
    if (argc >= 2 && !strcmp(argv[1], "arm")) {
        arm::Ramp r;
        arm::Config c;
        for (int i = 0; i < 4; i++) c.rate_mrad_s[i] = ARM_RAMP_MRAD_S[i];
        c.grip_rate_us_s = GRIP_RATE_US_S; c.grip_backoff_us = GRIP_BACKOFF_US; c.grip_stall_ca = GRIP_STALL_CA; c.grip_dwell_10ms = GRIP_DWELL_10MS;
        r.init(ARM_STOW_Q4, ARM_JOINT_MIN_Q4, ARM_JOINT_MAX_Q4, c, GRIP_OPEN_US, GRIP_CLOSE_US);
        char word[16];
        while (scanf("%15s", word) == 1) {
            if (!strcmp(word, "cmd")) {
                float q[4]; unsigned close;
                for (int i = 0; i < 4; i++) { unsigned bits; if (scanf("%x", &bits) != 1) return 3; memcpy(&q[i], &bits, 4); }
                if (scanf("%u", &close) != 1) return 3;
                r.command(q, close != 0);
            } else if (!strcmp(word, "step")) {
                unsigned dt; int ca;
                if (scanf("%u %d", &dt, &ca) != 2) return 3;
                r.step((uint16_t)dt, (int16_t)ca);
                printf("%ld %ld %ld %ld %d %u %d %u %u %d %d\n", (long)r.pos[0], (long)r.pos[1], (long)r.pos[2], (long)r.pos[3], r.grip_us,
                       r.grip_phase, r.active_done ? 1 : 0, r.wp_seq, r.pending(), r.grip_contact ? 1 : 0, r.overflow ? 1 : 0);
            } else if (!strcmp(word, "freeze")) {
                int f; if (scanf("%d", &f) != 1) return 3;
                r.setFrozen(f != 0);
            } else if (!strcmp(word, "config")) {
                char hex[27]; uint8_t b[13];
                if (scanf("%26s", hex) != 1) return 3;
                for (int i = 0; i < 13; i++) { char h[3] = {hex[2 * i], hex[2 * i + 1], 0}; b[i] = (uint8_t)strtoul(h, nullptr, 16); }
                printf("cfg %d\n", r.configure(b) ? 1 : 0);
            } else if (!strcmp(word, "pulse")) {
                long q4; int j;
                if (scanf("%ld %d", &q4, &j) != 2) return 3;
                printf("%d\n", arm::Ramp::pulse((int32_t)q4, ARM_SERVO_ZERO_US[j], ARM_SERVO_DIR[j], ARM_SERVO_US_PER_RAD, 500, 2500));
            } else {
                return 3;
            }
        }
        return 0;
    }
    if (argc >= 4 && !strcmp(argv[1], "build")) {
        uint8_t id = (uint8_t)strtoul(argv[2], nullptr, 0);
        uint8_t payload[48];
        size_t n = strlen(argv[3]) / 2;
        for (size_t i = 0; i < n; i++) { char h[3] = {argv[3][2 * i], argv[3][2 * i + 1], 0}; payload[i] = (uint8_t)strtoul(h, nullptr, 16); }
        uint8_t out[64];
        uint8_t len = proto::build(out, id, payload, (uint8_t)n);
        for (uint8_t i = 0; i < len; i++) printf("%02x", out[i]);
        printf("\n");
        return 0;
    }
    return 2;
}
