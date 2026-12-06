#!/usr/bin/env python3
"""Prints the id and length of every 0xAA-framed frame that arrives from the Arduino Mega (frame layout: docs/mega_protocol.md). It does not check the checksum.
Usage: python3 tools/test_serial.py [PORT]. Default PORT is /dev/ttyUSB0; the Mega's usual alias is /dev/ttyMEGA (pass it explicitly).
"""
import time
import struct
import serial
import sys

PORT = sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyUSB0'
BAUD = 115200

print(f"Opening {PORT} at {BAUD} baud...")
try:
    ser = serial.Serial(PORT, BAUD, timeout=1.0)
    print("Connected. Listening for packets...")
    while True:
        b = ser.read(1)
        if b and b[0] == 0xAA:
            header = ser.read(2)
            if len(header) == 2:
                msg_id, length = header[0], header[1]
                payload = ser.read(length)
                cs = ser.read(1)
                print(f"Received Msg ID: 0x{msg_id:02X}, Len: {length}")
except KeyboardInterrupt:
    print("Exiting...")
except Exception as e:
    print(f"Error: {e}")
