#!/usr/bin/env python3
"""Read-only status of the Pi's UPS HAT (E) battery shield over I2C (address 0x2d, register map from the vendor sample ups.py found on the Pi 2026-12-15).
Prints battery voltage, current, percent and the 4 cell voltages every 2 s. It NEVER shuts the Pi down (the vendor sample runs `poweroff` after 60 s of
low cell voltage: not copied on purpose; decide with the owner if a safe-shutdown guard is wanted). Needs python3-smbus, I2C enabled.
Usage: python3 tools/real/ups_hat_status.py [--once]"""
import argparse
import time

import smbus

ADDR = 0x2D
LOW_CELL_MV = 3150          # vendor threshold: a cell below this while not charging = battery nearly empty


def read(bus):
    d = bus.read_i2c_block_data(ADDR, 0x20, 0x0C)
    cur = d[2] | d[3] << 8
    cur = cur - 0xFFFF if cur > 0x7FFF else cur
    c = bus.read_i2c_block_data(ADDR, 0x30, 0x08)
    cells = [c[i] | c[i + 1] << 8 for i in range(0, 8, 2)]
    return {'battery_mv': d[0] | d[1] << 8, 'battery_ma': cur, 'percent': d[4] | d[5] << 8, 'cells_mv': cells}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--once', action='store_true')
    a = ap.parse_args()
    bus = smbus.SMBus(1)
    while True:
        s = read(bus)
        low = any(v < LOW_CELL_MV for v in s['cells_mv']) and s['battery_ma'] < 50
        print(f"Pi battery {s['battery_mv']} mV {s['battery_ma']} mA {s['percent']} %  cells {s['cells_mv']}" + ('  LOW: charge now' if low else ''))
        if a.once:
            return
        time.sleep(2.0)


if __name__ == '__main__':
    main()
