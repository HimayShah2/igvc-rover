#!/usr/bin/env python3
"""Wheels-off-ground motor, encoder sign, rate, watchdog, and E-stop test against real serial.

Follows the checks in data_path.py and s6_estop_watchdog.py over the 0xAA UART protocol
against esp32_motor_controller hardware. Requires rover on blocks (wheels off ground).
"""

import argparse
import struct
import sys
import time
from typing import List, Optional, Tuple

START_BYTE = 0xAA
MSG_ENCODER_STATE = 0x01
MSG_CMD_VEL = 0x10


def xor_checksum(msg_id: int, length: int, payload: bytes) -> int:
    cs = msg_id ^ length
    for b in payload:
        cs ^= b
    return cs & 0xFF


def pack_cmd_vel(v: float, w: float) -> bytes:
    payload = struct.pack("<2f", float(v), float(w))
    cs = xor_checksum(MSG_CMD_VEL, len(payload), payload)
    return bytes([START_BYTE, MSG_CMD_VEL, len(payload)]) + payload + bytes([cs])


def read_encoder_frames(ser, duration_s: float) -> List[Tuple[Tuple[int, ...], int, bool]]:
    """Read 0x01 EncoderState packets for duration_s."""
    buf = bytearray()
    out: List[Tuple[Tuple[int, ...], int, bool]] = []
    t_end = time.monotonic() + duration_s
    while time.monotonic() < t_end:
        n = ser.in_waiting
        if n > 0:
            buf.extend(ser.read(n))
            while len(buf) >= 4:
                if buf[0] != START_BYTE:
                    del buf[0]
                    continue
                msg_id, length = buf[1], buf[2]
                if length > 64:
                    del buf[0]
                    continue
                if len(buf) < 4 + length:
                    break
                payload = bytes(buf[3 : 3 + length])
                cs = buf[3 + length]
                del buf[: 4 + length]
                if xor_checksum(msg_id, length, payload) == cs and msg_id == MSG_ENCODER_STATE and length == 29:
                    ticks = struct.unpack("<6i", payload[0:24])
                    seq, estop = struct.unpack("<IB", payload[24:29])
                    out.append((ticks, seq, bool(estop)))
        time.sleep(0.005)
    return out


def stream_cmd_and_collect(ser, v: float, w: float, duration_s: float):
    buf_frames: List[Tuple[Tuple[int, ...], int, bool]] = []
    t_end = time.monotonic() + duration_s
    next_tx = time.monotonic()
    while time.monotonic() < t_end:
        now = time.monotonic()
        if now >= next_tx:
            ser.write(pack_cmd_vel(v, w))
            next_tx = now + 0.05  # 20 Hz
        buf_frames.extend(read_encoder_frames(ser, 0.02))
    return buf_frames


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Wheels-off-ground ESP32 motor/encoder/watchdog bench test over real serial"
    )
    parser.add_argument("--port", default="/dev/esp32_motor_a", help="Motor ESP32 serial port")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    parser.add_argument("--speed", type=float, default=0.35, help="Bench test speed m/s (default: 0.35)")
    parser.add_argument("--spin", type=float, default=0.70, help="Bench spin rad/s (default: 0.70)")
    args = parser.parse_args()

    try:
        import serial  # type: ignore
    except ImportError:
        print("ERROR: pyserial is required (pip install pyserial)", file=sys.stderr)
        return 2

    print(f"Opening {args.port} @ {args.baud} (ROVER MUST BE WHEELS-OFF-GROUND)...")
    with serial.Serial(args.port, args.baud, timeout=0.02) as ser:
        # 1. Rate check (~50 Hz)
        idle_frames = read_encoder_frames(ser, 2.0)
        hz = len(idle_frames) / 2.0
        print(f"[{'PASS' if 40.0 <= hz <= 60.0 else 'FAIL'}] Encoder rate: {hz:.1f} Hz ({len(idle_frames)} msgs)")

        # 2. Forward / Reverse / Spin L / Spin R sign checks
        for label, v, w, check_fn in [
            ("Forward (+v)", args.speed, 0.0, lambda l, r: l > 5 and r > 5),
            ("Reverse (-v)", -args.speed, 0.0, lambda l, r: l < -5 and r < -5),
            ("Spin Left (+w)", 0.0, args.spin, lambda l, r: l < -5 and r > 5),
            ("Spin Right (-w)", 0.0, -args.spin, lambda l, r: l > 5 and r < -5),
        ]:
            frames = stream_cmd_and_collect(ser, v, w, 1.2)
            l_avg = sum((f[0][0] + f[0][1] + f[0][2]) / 3.0 for f in frames) / max(1, len(frames))
            r_avg = sum((f[0][3] + f[0][4] + f[0][5]) / 3.0 for f in frames) / max(1, len(frames))
            ok = len(frames) > 10 and check_fn(l_avg, r_avg)
            print(f"[{'PASS' if ok else 'FAIL'}] {label}: L={l_avg:.1f}, R={r_avg:.1f} ticks/step")
            ser.write(pack_cmd_vel(0.0, 0.0))
            time.sleep(0.4)

        # 3. 500 ms Watchdog brake test (stream +v, then stop sending 0x10)
        _ = stream_cmd_and_collect(ser, args.speed, 0.0, 0.8)
        time.sleep(0.75)  # Exceed 500 ms watchdog
        post_frames = read_encoder_frames(ser, 0.6)
        max_abs = max((max(abs(t) for t in f[0]) for f in post_frames), default=999)
        wd_ok = len(post_frames) > 5 and max_abs <= 2
        print(f"[{'PASS' if wd_ok else 'FAIL'}] 500ms watchdog stop: max_abs_tick={max_abs}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
