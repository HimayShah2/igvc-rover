// Host-side driver for include/protocol.h (built with g++, run by tests/test_mega_firmware_protocol.py).
//   host_protocol parse           : raw bytes on stdin -> one line "id len hex" per valid frame accepted
//   host_protocol build <id> <hex>: prints the frame the firmware would send, as hex
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "../include/protocol.h"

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
