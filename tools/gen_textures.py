#!/usr/bin/env python3
"""Generate simulation sign, traffic-signal, and checkpoint QR textures.

Pure Python + OpenCV + NumPy (no ROS dependencies).
Outputs 512x512 PNG files into src/igvc_simulation/textures/.
"""

import argparse
from pathlib import Path
from typing import Tuple

import cv2
import numpy as np

SIZE = 512
DEFAULT_OUT_DIR = (
    Path(__file__).resolve().parent.parent / "src" / "igvc_simulation" / "textures"
)


def _draw_turn_arrow(direction: str) -> np.ndarray:
    """Render a 512x512 blue signboard with a crisp white border and left/right arrow."""
    img = np.full((SIZE, SIZE, 3), (185, 85, 0), dtype=np.uint8)  # BGR royal blue
    # Outer white border frame
    cv2.rectangle(img, (8, 8), (SIZE - 9, SIZE - 9), (255, 255, 255), thickness=10)

    if direction == "left":
        pts = np.array(
            [
                [110, 256],
                [290, 110],
                [290, 198],
                [410, 198],
                [410, 314],
                [290, 314],
                [290, 402],
            ],
            dtype=np.int32,
        )
    else:
        pts = np.array(
            [
                [402, 256],
                [222, 110],
                [222, 198],
                [102, 198],
                [102, 314],
                [222, 314],
                [222, 402],
            ],
            dtype=np.int32,
        )
    cv2.fillPoly(img, [pts], (255, 255, 255))
    return img


def _draw_speed_limit(limit: int) -> np.ndarray:
    """Render a 512x512 circular red-ring speed limit sign matching sign_speed_20.png."""
    img = np.full((SIZE, SIZE, 3), 255, dtype=np.uint8)
    center = (SIZE // 2, SIZE // 2)
    cv2.circle(img, center, 238, (0, 0, 225), thickness=34, lineType=cv2.LINE_AA)

    label = str(limit)
    font = cv2.FONT_HERSHEY_SIMPLEX
    scale = 5.4
    thickness = 22
    (tw, th), _ = cv2.getTextSize(label, font, scale, thickness)
    org = ((SIZE - tw) // 2, (SIZE + th) // 2)
    cv2.putText(img, label, org, font, scale, (25, 25, 25), thickness, cv2.LINE_AA)
    return img


def _draw_traffic_signal(active: str) -> np.ndarray:
    """Render a 512x512 3-lamp traffic signal face with one lamp illuminated."""
    img = np.full((SIZE, SIZE, 3), (38, 38, 42), dtype=np.uint8)
    # Dark outer housing bezel
    cv2.rectangle(img, (136, 16), (376, 496), (22, 22, 25), thickness=-1)
    cv2.rectangle(img, (136, 16), (376, 496), (90, 90, 95), thickness=6)

    lamps: Tuple[Tuple[str, int, Tuple[int, int, int], Tuple[int, int, int]], ...] = (
        ("red", 104, (0, 0, 250), (18, 18, 55)),
        ("amber", 256, (0, 195, 255), (15, 45, 58)),
        ("green", 408, (40, 235, 40), (18, 52, 18)),
    )
    cx = SIZE // 2
    radius = 60
    for name, cy, bgr_on, bgr_off in lamps:
        color = bgr_on if name == active else bgr_off
        cv2.circle(img, (cx, cy), radius, color, thickness=-1, lineType=cv2.LINE_AA)
        cv2.circle(img, (cx, cy), radius + 3, (12, 12, 14), thickness=5, lineType=cv2.LINE_AA)
    return img


def _draw_qr_checkpoint(text: str) -> np.ndarray:
    """Render a crisp 512x512 QR code PNG via OpenCV's built-in QRCodeEncoder."""
    encoder = cv2.QRCodeEncoder_create()
    raw = encoder.encode(text)
    bordered = cv2.copyMakeBorder(raw, 4, 4, 4, 4, cv2.BORDER_CONSTANT, value=255)
    resized = cv2.resize(bordered, (SIZE, SIZE), interpolation=cv2.INTER_NEAREST)
    return cv2.cvtColor(resized, cv2.COLOR_GRAY2BGR)


def generate_textures(out_dir: Path, overwrite: bool = False) -> dict:
    """Generate missing (or all, when overwrite=True) required texture PNGs."""
    out_dir.mkdir(parents=True, exist_ok=True)
    targets = {
        "sign_arrow_left.png": lambda: _draw_turn_arrow("left"),
        "sign_arrow_right.png": lambda: _draw_turn_arrow("right"),
        "sign_speed_30.png": lambda: _draw_speed_limit(30),
        "sign_speed_50.png": lambda: _draw_speed_limit(50),
        "signal_red.png": lambda: _draw_traffic_signal("red"),
        "signal_amber.png": lambda: _draw_traffic_signal("amber"),
        "signal_green.png": lambda: _draw_traffic_signal("green"),
        "qr_cp01.png": lambda: _draw_qr_checkpoint("IGVC_CP_01"),
    }

    written = []
    skipped = []
    for filename, builder in targets.items():
        path = out_dir / filename
        if path.exists() and not overwrite:
            skipped.append(filename)
            continue
        img = builder()
        if not cv2.imwrite(str(path), img):
            raise RuntimeError(f"Failed to write texture: {path}")
        written.append(filename)

    return {"written": written, "skipped": skipped, "out_dir": str(out_dir)}


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate IGVC simulation sign & QR textures.")
    parser.add_argument("--out-dir", type=Path, default=DEFAULT_OUT_DIR, help="Output textures directory")
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="Regenerate existing textures too (default: generate missing only)",
    )
    args = parser.parse_args()

    res = generate_textures(args.out_dir, overwrite=args.overwrite)
    print(f"Texture output dir: {res['out_dir']}")
    print(f"Generated ({len(res['written'])}): {res['written']}")
    print(f"Preserved existing ({len(res['skipped'])}): {res['skipped']}")


if __name__ == "__main__":
    main()
