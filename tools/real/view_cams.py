#!/usr/bin/env python3
# Merged from the Pi (ran on the real rover, 2026-12-15). View both USB webcams side by side; devices are arguments (Pi: /dev/video0 and /dev/video2).
import argparse
import cv2
import numpy as np


def open_cam(dev: str, w: int, h: int) -> cv2.VideoCapture:
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
    cap.set(cv2.CAP_PROP_FPS, 15)
    return cap


def read_or_blank(cap: cv2.VideoCapture, label: str, w: int, h: int) -> np.ndarray:
    ok, frame = cap.read()
    if not ok or frame is None:
        frame = np.zeros((h, w, 3), dtype=np.uint8)
        cv2.putText(frame, f"{label} (NO SIGNAL)", (20, h // 2),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
        return frame
    if frame.shape[1] != w or frame.shape[0] != h:
        frame = cv2.resize(frame, (w, h))
    cv2.putText(frame, label, (12, 28),
                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 0), 2)
    return frame


def main():
    ap = argparse.ArgumentParser(description="View top and bottom webcams stacked vertically")
    ap.add_argument("--top", default="/dev/video0", help="Top camera device")
    ap.add_argument("--bottom", default="/dev/video2", help="Bottom camera device")
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=360)
    args = ap.parse_args()

    cap_top = open_cam(args.top, args.width, args.height)
    cap_bot = open_cam(args.bottom, args.width, args.height)

    try:
        while True:
            f_top = read_or_blank(cap_top, f"TOP ({args.top})", args.width, args.height)
            f_bot = read_or_blank(cap_bot, f"BOTTOM ({args.bottom})", args.width, args.height)
            stacked = cv2.vconcat([f_top, f_bot])
            cv2.imshow("IGVC Webcams (Top / Bottom) - press q to quit", stacked)
            if (cv2.waitKey(1) & 0xFF) in (ord("q"), 27):
                break
    finally:
        cap_top.release()
        cap_bot.release()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
