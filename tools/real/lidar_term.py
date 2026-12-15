#!/usr/bin/env python3
# Merged from the Pi (ran on the real rover, 2026-12-15). Terminal Braille view of /scan (needs a running sllidar_node).
import argparse
import math
import shutil
import sys
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

# Unicode Braille 2x4 dot bit offsets: (dx in 0..1, dy in 0..3) -> bit
_BRAILLE_BITS = (
    (0x01, 0x02, 0x04, 0x40),  # left column  (x=0, y=0..3)
    (0x08, 0x10, 0x20, 0x80),  # right column (x=1, y=0..3)
)


def _draw_line(buf, px_w, px_h, x0, y0, x1, y1):
    """Bresenham line in Braille sub-pixel coordinates."""
    dx = abs(x1 - x0)
    dy = abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx - dy
    while True:
        if 0 <= x0 < px_w and 0 <= y0 < px_h:
            buf[y0 // 4][x0 // 2] |= _BRAILLE_BITS[x0 & 1][y0 & 3]
        if x0 == x1 and y0 == y1:
            break
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x0 += sx
        if e2 < dx:
            err += dx
            y0 += sy


class LidarTerm(Node):
    def __init__(self, max_range: float, connect_dist: float):
        super().__init__("lidar_term")
        self.max_range = max_range
        self.connect_dist = connect_dist
        self.sub = self.create_subscription(
            LaserScan, "/scan", self.on_scan, qos_profile_sensor_data
        )
        sys.stdout.write("\033[2J")

    def on_scan(self, msg: LaserScan):
        cols, rows = shutil.get_terminal_size((120, 40))
        cw = max(20, cols)
        ch = max(10, rows - 2)
        px_w = cw * 2
        px_h = ch * 4

        # Braille cells are roughly square in pixels (2px wide x 4px tall ~= 1:1 terminal aspect)
        cx = px_w // 2
        cy = px_h // 2
        half_px = min(cx, cy) - 1
        scale = half_px / self.max_range

        buf = [[0] * cw for _ in range(ch)]

        # Subtle center crosshair
        for x in range(0, px_w, 4):
            buf[cy // 4][x // 2] |= _BRAILLE_BITS[x & 1][cy & 3]
        for y in range(0, px_h, 4):
            buf[y // 4][cx // 2] |= _BRAILLE_BITS[cx & 1][y & 3]

        valid = 0
        nearest = float("inf")
        prev = None
        angle = msg.angle_min
        max_r = min(msg.range_max, self.max_range)

        for r in msg.ranges:
            if msg.range_min <= r <= max_r and math.isfinite(r):
                valid += 1
                if r < nearest:
                    nearest = r
                wx = r * math.cos(angle)  # forward (+x -> UP)
                wy = r * math.sin(angle)  # left    (+y -> LEFT)
                px = int(round(cx - wy * scale))
                py = int(round(cy - wx * scale))
                if 0 <= px < px_w and 0 <= py < px_h:
                    buf[py // 4][px // 2] |= _BRAILLE_BITS[px & 1][py & 3]
                if (
                    self.connect_dist > 0.0
                    and prev is not None
                    and math.hypot(wx - prev[0], wy - prev[1]) <= self.connect_dist
                ):
                    _draw_line(buf, px_w, px_h, prev[2], prev[3], px, py)
                prev = (wx, wy, px, py)
            else:
                prev = None
            angle += msg.angle_increment

        lines = []
        rcx, rcy = cx // 2, cy // 4
        for r_idx, row in enumerate(buf):
            if r_idx == rcy:
                chars = [chr(0x2800 + v) if v else " " for v in row]
                chars[rcx] = "▲"
                lines.append("".join(chars))
            else:
                lines.append("".join(chr(0x2800 + v) if v else " " for v in row))

        nearest_str = f"{nearest:.2f}m" if nearest < float("inf") else "none"
        header = (
            f" /scan  area={self.max_range * 2:.1f}x{self.max_range * 2:.1f}m (±{self.max_range:.1f}m)"
            f"  grid={px_w}x{px_h}  pts={valid}  nearest={nearest_str}  (Ctrl+C quit)"
        )
        out = "\033[H" + header[:cw].ljust(cw) + "\n" + "\n".join(lines)
        sys.stdout.write(out)
        sys.stdout.flush()


def main():
    ap = argparse.ArgumentParser(description="High-res Braille 2D terminal viewer for /scan")
    ap.add_argument("--range", type=float, default=6.0, help="Max display radius in meters (default 6.0 -> 12x12m)")
    ap.add_argument("--connect", type=float, default=0.25, help="Connect points closer than N meters into lines (0 to disable)")
    args = ap.parse_args()

    rclpy.init()
    node = LidarTerm(args.range, args.connect)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
