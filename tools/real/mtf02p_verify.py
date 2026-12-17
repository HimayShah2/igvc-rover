#!/usr/bin/env python3
"""MTF-02P MicoLink check on the Raspberry Pi 5 UART. No ROS needed. Standalone (no repo imports).

Wiring (Pi 5 40-pin header, 3.3 V logic, NO level shifter needed):
  sensor TX -> Pi pin 10 (GPIO15, RXD)   sensor RX -> Pi pin 8 (GPIO14, TXD, optional)
  sensor GND -> Pi pin 6                  sensor VCC -> its rated supply (check the MTF-02P datasheet)
Enable the UART: add 'dtparam=uart0=on' to /boot/firmware/config.txt, reboot. Port: /dev/ttyAMA0.
Run:  python3 mtf02p_verify.py --port /dev/ttyAMA0 --baud 115200
Frame (MicoLink): EF dev sys msg seq len payload[len] sum8(all bytes before checksum). msg 0x51 = 20-byte range+flow.
"""
import argparse, struct, sys, time
import serial  # python3-serial

HEAD, MSG_RANGE = 0xEF, 0x51

def parse(buf):
    """Return (frames, rest, bad). frames = list of (msg_id, payload)."""
    out, bad, i = [], 0, 0
    while True:
        j = buf.find(bytes([HEAD]), i)
        if j < 0:
            return out, b"", bad
        if len(buf) - j < 6:
            return out, buf[j:], bad
        ln = buf[j + 5]
        if ln > 64:
            i = j + 1; continue
        end = j + 6 + ln
        if len(buf) < end + 1:
            return out, buf[j:], bad
        if sum(buf[j:end]) & 0xFF == buf[end]:
            out.append((buf[j + 3], bytes(buf[j + 6:end]))); i = end + 1
        else:
            bad += 1; i = j + 1

def main():
    a = argparse.ArgumentParser()
    a.add_argument("--port", default="/dev/ttyAMA0")
    a.add_argument("--baud", type=int, default=115200)
    a.add_argument("--seconds", type=float, default=0, help="0 = run until Ctrl-C")
    a.add_argument("--raw", action="store_true", help="also hex-dump received bytes")
    o = a.parse_args()
    s = serial.Serial(o.port, o.baud, timeout=0.1)
    buf, good, bad, other, nbytes = b"", 0, 0, {}, 0
    t0 = tlast = time.time()
    print("time_ms  dist_mm str prec dst  vx_cm/s vy_cm/s  q  fst")
    try:
        while not o.seconds or time.time() - t0 < o.seconds:
            d = s.read(256)
            nbytes += len(d)
            if o.raw and d: print(d.hex(" "))
            frames, buf, b = parse(buf + d); bad += b
            for mid, p in frames:
                if mid == MSG_RANGE and len(p) == 20:
                    good += 1
                    t, dist, st, pr, ds, _r, vx, vy, q, fs = struct.unpack_from("<IIBBBBhhBB", p)
                    print(f"{t:8d} {dist:7d} {st:3d} {pr:4d} {ds:3d} {vx:8d} {vy:7d} {q:3d} {fs:4d}")
                else:
                    other[mid] = other.get(mid, 0) + 1
            if time.time() - tlast >= 2:
                dt = time.time() - t0
                print(f"-- {nbytes} bytes, 0x51 ok {good} ({good/dt:.1f} Hz), bad checksum {bad}, other msgs {other}",
                      file=sys.stderr)
                if nbytes == 0: print("-- NO BYTES: check wiring, UART enabled, sensor power", file=sys.stderr)
                elif good == 0: print("-- bytes but no frames: wrong baud? try 921600/460800/230400", file=sys.stderr)
                tlast = time.time()
    except KeyboardInterrupt:
        pass
    print(f"RESULT: 0x51 frames {good}, bad checksum {bad}, other {other}")
    sys.exit(0 if good and bad <= good // 100 else 1)

if __name__ == "__main__":
    main()
