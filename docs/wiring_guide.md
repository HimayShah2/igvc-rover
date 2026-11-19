# IGVC Rover Wiring & Power Distribution Guide

## 1. Power Rails
- **Battery**: 3S LiPo (11.1V - 12.6V, 5000-6000 mAh), XT90 connector with 40A inline fuse.
- **Motor Bus**: 12V direct from battery through 40A E-stop relay to 3x BTS7960 drivers.
- **Compute Rail**: 5V @ 5A buck converter powering Raspberry Pi 5 via USB-C or GPIO header.
- **Logic Rail**: 5V @ 2A buck converter powering ESP32 boards, sensors, and status LEDs.
- **Servo Rail**: 5V/6V @ 3A buck converter powering 5x MG996R servos for manipulator.
