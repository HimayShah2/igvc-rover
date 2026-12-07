#!/usr/bin/env python3
"""Draw the printable checkerboard at true scale (OpenCV + Pillow): 10 x 7 squares = 9 x 6 inner corners, 25 mm squares, A4 landscape.

  python3 tools/calibration/make_checkerboard.py            -> docs/bringup/checkerboard_9x6_25mm.png and .pdf
Print at 100 percent ("actual size", never "fit to page") and measure one square with a ruler: it must be 25 mm.
"""
import argparse
import os

import cv2
import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))


def make(cols=9, rows=6, square_mm=25.0, page_mm=(297.0, 210.0), px_per_mm=6.0):
    sq = int(round(square_mm * px_per_mm))                         # whole pixels per square: 150 px = 25.0 mm at 6 px/mm
    w, h = int(round(page_mm[0] * px_per_mm)), int(round(page_mm[1] * px_per_mm))
    page = np.full((h, w), 255, np.uint8)
    nx, ny = cols + 1, rows + 1
    x0, y0 = (w - nx * sq) // 2, (h - ny * sq) // 2
    for j in range(ny):
        for i in range(nx):
            if (i + j) % 2 == 0:
                page[y0 + j * sq:y0 + (j + 1) * sq, x0 + i * sq:x0 + (i + 1) * sq] = 0
    # ruler bar: 100 mm to check the print scale, and the text
    ry = h - int(14 * px_per_mm)
    cv2.line(page, (int(12 * px_per_mm), ry), (int(112 * px_per_mm), ry), 0, 3)
    for k in range(11):
        xx = int((12 + 10 * k) * px_per_mm)
        cv2.line(page, (xx, ry - 12), (xx, ry + 12), 0, 3)
    cv2.putText(page, 'Print at 100 percent. This bar is 100 mm, one square is %g mm. %dx%d inner corners.' % (square_mm, cols, rows),
                (int(12 * px_per_mm), ry + 48), cv2.FONT_HERSHEY_SIMPLEX, 1.1, 0, 2, cv2.LINE_AA)
    return page, 25.4 * px_per_mm


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--out', default=os.path.join(REPO, 'docs', 'bringup', 'checkerboard_9x6_25mm'), help='output path without extension')
    ap.add_argument('--square-mm', type=float, default=25.0)
    a = ap.parse_args()
    page, dpi = make(square_mm=a.square_mm)
    cv2.imwrite(a.out + '.png', page)
    from PIL import Image
    im = Image.fromarray(page)
    im.save(a.out + '.png', dpi=(dpi, dpi))
    im.convert('RGB').save(a.out + '.pdf', resolution=dpi)
    print('wrote %s.png and .pdf (%d x %d px, %.2f dpi: print at 100 percent, measure a square: %g mm)' % (a.out, page.shape[1], page.shape[0], dpi, a.square_mm))


if __name__ == '__main__':
    main()
