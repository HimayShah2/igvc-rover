"""Live view on the Pi web port (owner rule 2026-12-18: every run streams both cameras and the LiDAR view).

http://<pi>:<port>/            page with the three views
http://<pi>:<port>/top.mjpg    top camera (JPEG from /camera/image_annotated/compressed, forwarded, no re-encode)
http://<pi>:<port>/down.mjpg   bottom camera (JPEG from /camera_down/image_raw/compressed, forwarded)
http://<pi>:<port>/lidar.mjpg  top-down LiDAR view drawn here: /scan points, rover outline, the 5 ultrasonic cones and ranges

The LiDAR view is drawn at view_hz (default 5 Hz) only while a client watches, so it costs nothing when nobody looks.
"""
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, LaserScan, Range

US_NAMES = ('fl', 'fr', 'rl', 'rr', 'rear')
PAGE = b"""<!doctype html><html><head><title>rover live view</title>
<style>body{background:#111;color:#ddd;font-family:sans-serif;margin:8px}img{max-width:32%;margin:2px;border:1px solid #444}</style>
</head><body><div>top camera | bottom camera | LiDAR (grey = scan, green = rover, orange = ultrasonic)</div>
<img src="/top.mjpg"><img src="/down.mjpg"><img src="/lidar.mjpg"></body></html>"""


def us_poses(length, width, inset_x, inset_y, rear_inset_x, yaws):
    """{name: (x, y, yaw)} in base_link; same layout as igvc_planning.ultrasonic_avoidance.compute_sensor_poses."""
    xa = max(0.0, 0.5 * length - inset_x)
    ya = max(0.0, 0.5 * width - inset_y)
    return {'fl': (xa, ya, yaws['fl']), 'fr': (xa, -ya, yaws['fr']), 'rl': (-xa, ya, yaws['rl']),
            'rr': (-xa, -ya, yaws['rr']), 'rear': (-max(0.0, 0.5 * length - rear_inset_x), 0.0, yaws['rear'])}


def draw_lidar(scan, us, poses, length, width, lidar_x, fov, size=480, span_m=8.0):
    """Top-down image, rover centre in the middle, forward = up. scan = (angle_min, inc, ranges) or None."""
    img = np.full((size, size, 3), 20, np.uint8)
    k = size / span_m
    c = size // 2

    def px(x, y):                                   # base_link (x fwd, y left) -> pixel
        return int(c - y * k), int(c - x * k)
    for r in (1, 2, 3):
        cv2.circle(img, (c, c), int(r * k), (50, 50, 50), 1)
        cv2.putText(img, f'{r} m', (c + 3, c - int(r * k) + 12), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (90, 90, 90), 1)
    hl, hw = length / 2, width / 2
    cv2.polylines(img, [np.array([px(hl, hw), px(hl, -hw), px(-hl, -hw), px(-hl, hw)], np.int32)], True, (0, 200, 0), 2)
    cv2.line(img, px(0, 0), px(hl + 0.2, 0), (0, 200, 0), 1)
    if scan is not None:
        a0, inc, rr = scan
        r = np.asarray(rr, dtype=float)
        a = a0 + inc * np.arange(len(r))
        ok = np.isfinite(r) & (r > 0.05)
        xs = lidar_x + r[ok] * np.cos(a[ok])
        ys = r[ok] * np.sin(a[ok])
        for x, y in zip(xs, ys):
            p = px(x, y)
            if 0 <= p[0] < size and 0 <= p[1] < size:
                img[max(0, p[1] - 1):p[1] + 2, max(0, p[0] - 1):p[0] + 2] = (220, 220, 220)
    for n, (sx, sy, syaw) in poses.items():
        rng = us.get(n)
        col = (0, 140, 255) if rng is not None and math.isfinite(rng) else (80, 80, 80)
        d = rng if rng is not None and math.isfinite(rng) else 0.3
        pts = [px(sx, sy)] + [px(sx + d * math.cos(syaw + t), sy + d * math.sin(syaw + t))
                              for t in np.linspace(-fov / 2, fov / 2, 7)]
        cv2.polylines(img, [np.array(pts, np.int32)], True, col, 1)
        lbl = f'{n} {rng:.2f}' if rng is not None and math.isfinite(rng) else f'{n} --'
        cv2.putText(img, lbl, px(sx + 0.15 * math.cos(syaw), sy + 0.15 * math.sin(syaw)), cv2.FONT_HERSHEY_SIMPLEX, 0.35, col, 1)
    if scan is None:
        cv2.putText(img, 'no /scan', (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
    return img


class LiveViewNode(Node):
    def __init__(self):
        super().__init__('live_view_node')
        dp = self.declare_parameter
        dp('port', 8080)
        dp('view_hz', 5.0)
        dp('top_topic', '/camera/image_annotated/compressed')
        dp('down_topic', '/camera_down/image_raw/compressed')
        dp('footprint_length', 0.98)
        dp('footprint_width', 0.71)
        dp('lidar_x', 0.28)
        dp('ultrasonic_fov', 0.5236)
        dp('ultrasonic_corner_inset_x', 0.04)
        dp('ultrasonic_corner_inset_y', 0.03)
        dp('ultrasonic_rear_inset_x', 0.03)
        for n, y in (('fl', 0.7854), ('fr', -0.7854), ('rl', 2.3562), ('rr', -2.3562), ('rear', 3.1416)):
            dp(f'ultrasonic_{n}_yaw', y)
        gp = lambda n: self.get_parameter(n).value
        self.len, self.wid, self.lidar_x, self.fov = float(gp('footprint_length')), float(gp('footprint_width')), float(gp('lidar_x')), float(gp('ultrasonic_fov'))
        self.poses = us_poses(self.len, self.wid, float(gp('ultrasonic_corner_inset_x')), float(gp('ultrasonic_corner_inset_y')),
                              float(gp('ultrasonic_rear_inset_x')), {n: float(gp(f'ultrasonic_{n}_yaw')) for n in US_NAMES})
        self.lock = threading.Lock()
        self.jpeg = {'top': None, 'down': None, 'lidar': None}
        self.seq = {'top': 0, 'down': 0, 'lidar': 0}
        self.scan = None
        self.us = {}
        self.us_t = {}
        self.watchers = 0
        self.create_subscription(CompressedImage, gp('top_topic'), lambda m: self._img('top', m), qos_profile_sensor_data)
        self.create_subscription(CompressedImage, gp('down_topic'), lambda m: self._img('down', m), qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self._scan, qos_profile_sensor_data)
        for n in US_NAMES:
            self.create_subscription(Range, f'/ultrasonic/{n}', lambda m, n=n: self._us(n, m), qos_profile_sensor_data)
        self.create_timer(1.0 / max(0.5, float(gp('view_hz'))), self._draw)
        node = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                name = {'/top.mjpg': 'top', '/down.mjpg': 'down', '/lidar.mjpg': 'lidar'}.get(self.path)
                if name is None:
                    self.send_response(200)
                    self.send_header('Content-Type', 'text/html')
                    self.end_headers()
                    self.wfile.write(PAGE)
                    return
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                self.end_headers()
                last = -1
                with node.lock:
                    node.watchers += 1
                try:
                    while rclpy.ok():
                        with node.lock:
                            s, j = node.seq[name], node.jpeg[name]
                        if j is None or s == last:
                            time.sleep(0.03)
                            continue
                        last = s
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                         + str(len(j)).encode() + b'\r\n\r\n' + j + b'\r\n')
                except (BrokenPipeError, ConnectionResetError):
                    pass
                finally:
                    with node.lock:
                        node.watchers -= 1

        port = int(gp('port'))
        try:
            self.httpd = ThreadingHTTPServer(('0.0.0.0', port), H)
        except OSError as e:
            self.get_logger().error(f'live view: port {port} not free ({e}); is the dashboard or another live view running?')
            self.httpd = None
            return
        self.httpd.daemon_threads = True
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()
        self.get_logger().info(f'live view on http://0.0.0.0:{port}/ (top camera, bottom camera, LiDAR + ultrasonics)')

    def _img(self, name, msg):
        with self.lock:
            self.jpeg[name] = bytes(msg.data)
            self.seq[name] += 1

    def _scan(self, msg):
        self.scan = (msg.angle_min, msg.angle_increment, list(msg.ranges))

    def _us(self, n, msg):
        self.us[n] = float(msg.range) if msg.min_range <= msg.range <= msg.max_range else float('inf')
        self.us_t[n] = time.monotonic()

    def _draw(self):
        if self.watchers <= 0:
            return
        now = time.monotonic()
        us = {n: r for n, r in self.us.items() if now - self.us_t.get(n, 0.0) < 1.0}
        img = draw_lidar(self.scan, us, self.poses, self.len, self.wid, self.lidar_x, self.fov)
        ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            with self.lock:
                self.jpeg['lidar'] = buf.tobytes()
                self.seq['lidar'] += 1


def main(args=None):
    rclpy.init(args=args)
    node = LiveViewNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.httpd is not None:
            node.httpd.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
