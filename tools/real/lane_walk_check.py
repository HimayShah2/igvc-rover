#!/usr/bin/env python3
# Merged from the Pi (ran on the real rover, 2026-12-15; was test_lane_walk.py). Standalone camera lane test, no ROS. Only needed with lane_enabled:=true (not the 2026 map).
"""Low-res, glare-resistant rectangular camera lane walk-test.

Features:
  - Runs at low resolution (default 320x180) for speed and noise suppression.
  - Strong line-only enhancement: Gaussian denoise + Morphological Top-Hat illumination
    normalization + HSV tape masks + elongated-contour line filter (rejects overhead
    light reflections and broad glare blobs).
  - No trapezium BEV warp; keeps the rectangular camera view.
  - Dedicated capture thread (BUFFERSIZE=1) + optional --web MJPEG stream.

Direction rule:
  - Both left & right lines seen -> STRAIGHT
  - Only left line seen          -> GO RIGHT
  - Only right line seen         -> GO LEFT
  - Neither seen                 -> NO LINE
"""
import argparse
import http.server
import math
import socketserver
import sys
import threading
import time

import cv2
import numpy as np


def detect_lane_rect(
    bgr: np.ndarray,
    roi_frac: float = 0.55,
    min_len_px: float = 28.0,
    max_thick_px: float = 40.0,
    min_aspect: float = 2.0,
    white_v: int = 215,
    tophat_thr: int = 38,
):
    """Detect elongated tape/lane lines in the lower rectangular ROI while rejecting glare blobs."""
    h, w = bgr.shape[:2]
    roi_top = int(round(h * (1.0 - roi_frac)))
    roi_bgr = bgr[roi_top:h, 0:w]
    h_roi = h - roi_top

    # 1. Smooth small specular sparkle / sensor noise
    smooth = cv2.GaussianBlur(roi_bgr, (5, 5), 0)
    hsv = cv2.cvtColor(smooth, cv2.COLOR_BGR2HSV)
    lab = cv2.cvtColor(smooth, cv2.COLOR_BGR2LAB)

    # 2. Local Top-Hat on Lab L-channel: removes broad ceiling-light glare gradients,
    #    keeping only bright structures narrower than the kernel (~line width).
    k_th = max(15, (int(round(w * 0.08)) | 1))
    se_th = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k_th, k_th))
    tophat_l = cv2.morphologyEx(lab[:, :, 0], cv2.MORPH_TOPHAT, se_th)
    mask_tophat = cv2.inRange(tophat_l, tophat_thr, 255)

    # 3. Color tape masks (strict white gated by Top-Hat so broad bright glare is suppressed)
    mask_white = cv2.inRange(hsv, np.array([0, 0, white_v], np.uint8), np.array([180, 40, 255], np.uint8))
    mask_white = cv2.bitwise_and(mask_white, mask_tophat)
    mask_yellow = cv2.inRange(hsv, np.array([18, 55, 90], np.uint8), np.array([38, 255, 255], np.uint8))
    mask_blue = cv2.inRange(hsv, np.array([95, 70, 80], np.uint8), np.array([130, 255, 255], np.uint8))
    mask_red1 = cv2.inRange(hsv, np.array([0, 85, 80], np.uint8), np.array([5, 255, 255], np.uint8))
    mask_red2 = cv2.inRange(hsv, np.array([168, 85, 80], np.uint8), np.array([180, 255, 255], np.uint8))
    mask_red = cv2.bitwise_or(mask_red1, mask_red2)

    # Combine non-floor masks (discard any mask covering >= 25% of ROI)
    roi_area = float(h_roi * w)
    combined = np.zeros((h_roi, w), dtype=np.uint8)
    for m in (mask_white, mask_yellow, mask_blue, mask_red):
        if np.count_nonzero(m) < 0.25 * roi_area:
            combined = cv2.bitwise_or(combined, m)

    # Light open to drop isolated pixels, close along lines to bridge tiny tape breaks
    k_open = cv2.getStructuringElement(cv2.MORPH_RECT, (3, 3))
    k_close = cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5))
    clean = cv2.morphologyEx(combined, cv2.MORPH_OPEN, k_open)
    clean = cv2.morphologyEx(clean, cv2.MORPH_CLOSE, k_close)

    # 4. Shape filter: keep ONLY elongated line-like contours (reject round/broad light reflections)
    contours, _ = cv2.findContours(clean, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    line_mask = np.zeros_like(clean)
    mid_x = w // 2
    left_cands = []   # (area, cx, cy)
    right_cands = []

    for cnt in contours:
        area = cv2.contourArea(cnt)
        if area < 40:
            continue
        rect = cv2.minAreaRect(cnt)
        (rcx, rcy), (rw, rh), _ = rect
        long_side = max(rw, rh)
        short_side = max(1.0, min(rw, rh))
        aspect = long_side / short_side

        if long_side < min_len_px or short_side > max_thick_px or aspect < min_aspect:
            continue

        # Check line orientation via fitLine: reject nearly horizontal glare streaks (< 20 deg from horiz)
        vx, vy, _, _ = cv2.fitLine(cnt, cv2.DIST_L2, 0, 0.01, 0.01).ravel()
        horiz_angle = math.degrees(math.atan2(abs(float(vy)), abs(float(vx))))
        if horiz_angle < 20.0:
            continue

        cv2.drawContours(line_mask, [cnt], -1, 255, -1)
        m = cv2.moments(cnt)
        if m["m00"] <= 0:
            continue
        cx = int(m["m10"] / m["m00"])
        cy = int(m["m01"] / m["m00"]) + roi_top
        if cx < mid_x:
            left_cands.append((area, cx, cy))
        else:
            right_cands.append((area, cx, cy))

    left_pt = max(left_cands, key=lambda c: c[0])[1:] if left_cands else None
    right_pt = max(right_cands, key=lambda c: c[0])[1:] if right_cands else None

    if left_pt is not None and right_pt is not None:
        direction = "STRAIGHT  ^ "
    elif left_pt is not None:
        direction = "GO RIGHT >>>"
    elif right_pt is not None:
        direction = "GO LEFT  <<<"
    else:
        direction = "NO LINE"

    return {
        "direction": direction,
        "left": left_pt,
        "right": right_pt,
        "roi_top": roi_top,
        "mask": line_mask,
    }


def draw_overlay(frame: np.ndarray, res: dict) -> np.ndarray:
    vis = frame.copy()
    h, w = vis.shape[:2]
    roi_top = res["roi_top"]
    mid_x = w // 2

    roi_view = vis[roi_top:h, 0:w]
    roi_view[res["mask"] > 0] = (255, 255, 0)

    cv2.line(vis, (0, roi_top), (w - 1, roi_top), (120, 120, 120), 1)
    cv2.line(vis, (mid_x, roi_top), (mid_x, h - 1), (80, 80, 80), 1)

    if res["left"] is not None:
        cv2.circle(vis, res["left"], 5, (0, 200, 255), -1)
    if res["right"] is not None:
        cv2.circle(vis, res["right"], 5, (0, 200, 255), -1)
    if res["left"] is not None and res["right"] is not None:
        cx = (res["left"][0] + res["right"][0]) // 2
        cy = (res["left"][1] + res["right"][1]) // 2
        cv2.line(vis, res["left"], res["right"], (0, 255, 0), 2)
        cv2.circle(vis, (cx, cy), 5, (0, 255, 0), -1)

    d = res["direction"]
    color = (0, 255, 0) if "STRAIGHT" in d else ((0, 220, 255) if "GO " in d else (0, 0, 255))
    l_txt = "L:OK" if res["left"] else "L:--"
    r_txt = "R:OK" if res["right"] else "R:--"
    cv2.rectangle(vis, (0, 0), (w, 24), (0, 0, 0), -1)
    cv2.putText(vis, f"{d} ({l_txt} {r_txt})", (6, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
    return vis


class LatestCamera:
    """Dedicated capture thread so V4L2 buffer never builds lag."""

    def __init__(self, dev: str, w: int = 320, h: int = 180, fps: int = 30):
        self.cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
        self.cap.set(cv2.CAP_PROP_FPS, fps)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if not self.cap.isOpened():
            sys.exit(f"ERROR: could not open camera {dev}")
        self.w, self.h = w, h
        self.lock = threading.Lock()
        self.frame = None
        self.stop_flag = False
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _loop(self):
        while not self.stop_flag:
            ok, f = self.cap.read()
            if ok and f is not None:
                if f.shape[1] != self.w or f.shape[0] != self.h:
                    f = cv2.resize(f, (self.w, self.h), interpolation=cv2.INTER_AREA)
                with self.lock:
                    self.frame = f
            else:
                time.sleep(0.01)

    def latest(self):
        with self.lock:
            return None if self.frame is None else self.frame.copy()

    def close(self):
        self.stop_flag = True
        self.thread.join(timeout=1.0)
        self.cap.release()


class _FrameHub:
    def __init__(self):
        self.lock = threading.Condition()
        self.jpeg = None

    def publish(self, bgr: np.ndarray, quality: int = 65):
        ok, buf = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), quality])
        if ok:
            with self.lock:
                self.jpeg = buf.tobytes()
                self.lock.notify_all()


def _start_web(hub: _FrameHub, port: int):
    html = (
        b"<!doctype html><html><head><title>IGVC Lane Walk Test</title>"
        b"<style>body{margin:0;background:#111;color:#eee;font-family:sans-serif;text-align:center}"
        b"img{width:min(96vw,800px);image-rendering:auto;margin-top:12px}</style></head>"
        b"<body><img src='/stream.mjpg'></body></html>"
    )

    class Handler(http.server.BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path in ("/", "/index.html"):
                self.send_response(200)
                self.send_header("Content-Type", "text/html")
                self.send_header("Content-Length", str(len(html)))
                self.end_headers()
                self.wfile.write(html)
                return
            if self.path == "/stream.mjpg":
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                try:
                    while True:
                        with hub.lock:
                            hub.lock.wait(timeout=1.0)
                            data = hub.jpeg
                        if data is None:
                            continue
                        self.wfile.write(
                            b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                            + str(len(data)).encode()
                            + b"\r\n\r\n"
                            + data
                            + b"\r\n"
                        )
                except (BrokenPipeError, ConnectionResetError):
                    return
            self.send_error(404)

        def log_message(self, fmt, *args):
            pass

    class Server(socketserver.ThreadingMixIn, http.server.HTTPServer):
        daemon_threads = True
        allow_reuse_address = True

    srv = Server(("0.0.0.0", port), Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    return srv


def main():
    ap = argparse.ArgumentParser(description="Low-res glare-resistant rectangular lane walk-test")
    ap.add_argument("--dev", default="/dev/video0", help="Webcam device (default /dev/video0)")
    ap.add_argument("--width", type=int, default=320, help="Processing width in px (default 320)")
    ap.add_argument("--height", type=int, default=180, help="Processing height in px (default 180)")
    ap.add_argument("--roi", type=float, default=0.55, help="Bottom fraction of image used as ROI (default 0.55)")
    ap.add_argument("--min-len", type=float, default=28.0, help="Min contour length in px (default 28)")
    ap.add_argument("--tophat-thr", type=int, default=38, help="Min Top-Hat contrast for white lines (default 38)")
    ap.add_argument("--white-v", type=int, default=215, help="Min HSV V for white lines (default 215)")
    ap.add_argument("--show", action="store_true", help="Show OpenCV window (requires X11 / ssh -X)")
    ap.add_argument("--web", action="store_true", help="Stream live feed to laptop browser")
    ap.add_argument("--port", type=int, default=8085, help="HTTP port for --web (default 8085)")
    args = ap.parse_args()

    cam = LatestCamera(args.dev, args.width, args.height, 30)
    hub = _FrameHub() if args.web else None
    if args.web:
        _start_web(hub, args.port)
        print(f"Web stream ready: open http://10.242.182.30:{args.port} in your laptop browser")

    print(f"Started {args.width}x{args.height} lane walk-test on {args.dev} (Ctrl+C to quit)")
    last_print = 0.0
    try:
        while True:
            frame = cam.latest()
            if frame is None:
                time.sleep(0.01)
                continue

            res = detect_lane_rect(
                frame,
                roi_frac=args.roi,
                min_len_px=args.min_len,
                white_v=args.white_v,
                tophat_thr=args.tophat_thr,
            )

            now = time.monotonic()
            if now - last_print >= 0.15:
                last_print = now
                l_txt = f"L({res['left'][0]},{res['left'][1]})" if res["left"] else "L(none)"
                r_txt = f"R({res['right'][0]},{res['right'][1]})" if res["right"] else "R(none)"
                print(f"[{res['direction']}]  {l_txt:<12}  {r_txt:<12}", flush=True)

            if args.show or args.web:
                vis = draw_overlay(frame, res)
                if args.web:
                    hub.publish(vis)
                if args.show:
                    cv2.imshow("IGVC Low-Res Lane Test - q to quit", vis)
                    if (cv2.waitKey(1) & 0xFF) in (ord("q"), 27):
                        break

            time.sleep(0.03)
    except KeyboardInterrupt:
        pass
    finally:
        cam.close()
        if args.show:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
