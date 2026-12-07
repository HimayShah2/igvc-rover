#!/usr/bin/env python3
"""Camera mount (height, pitch, roll, yaw) from a checkerboard that lies flat on the floor (cv2.solvePnP), plus the ground-projection check.

  python3 tools/calibration/camera_mount.py --camera bottom --board-x 1.20
  python3 tools/calibration/camera_mount.py --camera top --board-x 2.00 --board-y 0.0
  python3 tools/calibration/camera_mount.py --camera bottom --board-x 1.2 --image frame.png      (offline, no ROS)

Needs the intrinsics first (camera_intrinsics.py). Put the rover on a flat floor. Lay the printed board flat on the floor in front of the rover,
its LONG side (9 corners) across the rover, centred on the rover line. Measure from the middle of the wheel axles (base_link, on the ground) to the
CENTRE of the corner grid (the middle of the board): that is --board-x (forward, metres). If the grid is left of the centre line give --board-y (+ = left).
The whole board must be inside the image. Exit code: 0 = ground error under 2 cm, 1 = measured but over 2 cm, 2 = no image / no board / no intrinsics.
"""
import argparse
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import calib_common as K  # noqa: E402
cc = K.cc
import cv2  # noqa: E402
sys.path.insert(0, os.path.join(K.REPO, 'src', 'igvc_perception', 'igvc_perception'))
from lane_geometry import GroundProjector  # noqa: E402

GROUND_OK_CM = 2.0


def projector(size, hfov, mount, intr=None):
    return GroundProjector(width=size[0], height=size[1], hfov=hfov, cam_x=mount['x'], cam_y=mount['y'], cam_z=mount['z'], pitch=mount['pitch'], intrinsics=intr)


def measure(imgs, intr, pattern, square, bx, by):
    """Median mount over the frames that show the board. Returns (mount dict, per-frame list, last corners list)."""
    rows = []
    for img in imgs:
        c = cc.find_board(cc.to_gray(img), pattern)
        if c is None:
            continue
        m = cc.solve_mount(c, intr, pattern, square, bx, by)
        if m is not None:
            rows.append((m, c))
    return rows


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    K.common_args(ap)
    ap.add_argument('--board-x', type=float, required=True, help='metres from base_link (mid-axle, on the ground) forward to the CENTRE of the board corner grid')
    ap.add_argument('--board-y', type=float, default=0.0, help='metres left (+) of the rover centre line to the centre of the corner grid')
    ap.add_argument('--intrinsics', default='', help='camera_info YAML (default: the file of the camera from camera_intrinsics.py)')
    ap.add_argument('--frames', type=int, default=15, help='frames with the board to measure (the median is used)')
    ap.add_argument('--timeout', type=float, default=60.0, help='seconds to wait for the frames')
    ap.add_argument('--image', default='', help='offline: one image file instead of a topic')
    a = ap.parse_args(argv)
    cam = K.CAMERAS[a.camera]
    pattern = (a.cols, a.rows)
    ipath = a.intrinsics or cam['file']
    if not os.path.exists(ipath):
        print('ERROR: no intrinsics file %s. Run camera_intrinsics.py --camera %s first.' % (ipath, a.camera))
        return 2
    intr0 = cc.load_intrinsics(ipath)
    geo = K.load_geometry()
    p = cam['prefix']
    topic = a.topic or cam['topic']
    prev = a.preview or K.preview_path(a.camera, 'mount')

    imgs = []
    if a.image:
        im = cv2.imread(a.image)
        if im is None:
            print('ERROR: cannot read %s' % a.image)
            return 2
        imgs = [im]
    else:
        try:
            grab = K.Grabber(topic, 'camera_mount_%s' % a.camera)
        except Exception as e:
            print('ERROR: cannot start ROS (%s). Source /opt/ros/jazzy/setup.bash and the workspace.' % e)
            return 2
        t0, miss = time.time(), 0
        try:
            while len(imgs) < a.frames and time.time() - t0 < a.timeout:
                im = grab.next(2.0)
                if im is None:
                    miss += 1
                    if miss in (1, 5):
                        print('No image from %s yet ...' % topic, flush=True)
                    if miss >= 10:
                        print('ERROR: no image on %s for 20 s.' % topic)
                        return 2
                    continue
                c = cc.find_board(cc.to_gray(im), pattern)
                st = 'accepted' if c is not None else 'no_board'
                K.write_preview(prev, cc.draw_preview(im, pattern, c, st, None, 'board %d/%d' % (len(imgs) + (c is not None), a.frames)))
                if c is None:
                    print('no full board in the image: lay it flat, all %d x %d corners visible, no glare' % pattern, flush=True)
                    continue
                imgs.append(im)
                print('frame %d / %d with the board' % (len(imgs), a.frames), flush=True)
                time.sleep(0.1)
        finally:
            grab.close()
    if not imgs:
        print('ERROR: no frame with the board.')
        return 2
    size = (imgs[0].shape[1], imgs[0].shape[0])
    intr = intr0.scaled(*size)
    if (intr0.w, intr0.h) != size:
        print('NOTE: the image is %d x %d, the calibration was made at %d x %d: scaled (same field of view). For best results calibrate at the run size.' % (
            size[0], size[1], intr0.w, intr0.h))
    rows = measure(imgs, intr, pattern, a.square, a.board_x, a.board_y)
    if not rows:
        print('ERROR: the board was found but no physical camera pose fits (camera below the floor?). Check --board-x / --board-y and that the board lies flat.')
        return 2
    ms = [m for m, _ in rows]
    med = {k: float(np.median([m[k] for m in ms])) for k in ('x', 'y', 'z', 'yaw', 'pitch', 'roll', 'rms_px')}
    spread = {k: float(np.std([m[k] for m in ms])) for k in ('x', 'y', 'z', 'yaw', 'pitch', 'roll')}
    flip = sum(1 for m in ms if m['flip']) > len(ms) / 2
    deg = math.degrees

    cur = {'x': geo.get(p + 'x', 0.0), 'y': geo.get(p + 'y', 0.0), 'z': geo.get(p + 'z', 0.0), 'pitch': geo.get(p + 'pitch', 0.0),
           'roll': geo.get(p + 'roll', 0.0), 'yaw': geo.get(p + 'yaw', 0.0)}
    hfov_cfg = geo.get(p + 'hfov', cc.hfov_for_yaml(intr))
    # ground check, with the lane estimator's own GroundProjector, averaged over the frames
    def gcheck(proj):
        r = [cc.ground_errors(c, proj, pattern, a.square, a.board_x, a.board_y, m['flip']) for m, c in rows]
        r = [x for x in r if x['n']]
        if not r:
            return None
        return {k: float(np.mean([x[k] for x in r])) for k in ('dist_m', 'mean_cm', 'rms_cm', 'max_cm', 'bias_x_cm', 'bias_y_cm')}
    g_now = gcheck(projector(size, hfov_cfg, cur))
    g_int = gcheck(projector(size, hfov_cfg, cur, intr))
    g_cal = gcheck(projector(size, hfov_cfg, med, intr))

    print()
    print('=' * 64)
    print('RESULT %s: %d frames, board centre at x %.3f m, y %.3f m (base_link)' % (cam['role'], len(rows), a.board_x, a.board_y))
    print('PnP reprojection error: %.2f px (corner order %s)' % (med['rms_px'], 'turned 180 deg' if flip else 'normal'))
    print('%-22s %10s %10s %10s' % ('', 'measured', 'yaml now', 'change'))
    for label, k, unit, conv in (('camera height z', 'z', 'm', 1), ('camera x (ahead)', 'x', 'm', 1), ('camera y (left)', 'y', 'm', 1),
                                 ('pitch (nose down +)', 'pitch', 'deg', 1), ('roll', 'roll', 'deg', 1), ('yaw (left +)', 'yaw', 'deg', 1)):
        m, c = med[k], cur[k]
        if unit == 'deg':
            m, c = deg(m), deg(c)
        print('%-22s %10.3f %10.3f %+10.3f %s' % (label, m, c, m - c, unit))
    print('frame to frame spread: z %.1f mm, pitch %.2f deg' % (spread['z'] * 1000, deg(spread['pitch'])))
    print('camera height z = %.3f m   pitch = %.2f deg' % (med['z'], deg(med['pitch'])))
    if abs(med['roll']) > math.radians(1.0) or abs(med['yaw']) > math.radians(2.0):
        print('NOTE: roll %.1f deg / yaw %.1f deg are not zero. The lane projector assumes both are 0: straighten the camera, or the ground error below stays.' % (
            deg(med['roll']), deg(med['yaw'])))
    print()
    print('Ground projection check (lane estimator GroundProjector, board corners at about %.2f m):' % (g_cal or g_now or {'dist_m': a.board_x})['dist_m'])
    for label, g in (('yaml mount, ideal pinhole (what runs today)', g_now), ('yaml mount + calibrated intrinsics', g_int), ('measured mount + calibrated intrinsics', g_cal)):
        if g:
            print('  %-44s mean %.2f cm  max %.2f cm  (bias x %+.2f, y %+.2f cm)' % (label, g['mean_cm'], g['max_cm'], g['bias_x_cm'], g['bias_y_cm']))
        else:
            print('  %-44s no corner hits the ground' % label)
    final = g_cal['mean_cm'] if g_cal else float('inf')
    print('ground error with the measured mount: %.2f cm  (good: < %.0f cm)' % (final, GROUND_OK_CM))
    print('verdict: %s' % ('PASS' if final < GROUND_OK_CM else 'FAIL'))
    print()
    print('Paste into src/igvc_description/config/robot_geometry.yaml (check z with a tape measure, x and y only as good as your board position):')
    print('  %sz: %.3f' % (p, med['z']))
    print('  %spitch: %.4f      # rad = %.2f deg nose down' % (p, med['pitch'], deg(med['pitch'])))
    print('  %sx: %.3f          # lens ahead of base_link (from the board position)' % (p, med['x']))
    print('  %sy: %.3f' % (p, med['y']))
    print('  %sroll: %.4f       # URDF only' % (p, med['roll']))
    print('  %syaw: %.4f        # URDF only' % (p, med['yaw']))
    print('=' * 64)
    m0, c0 = rows[0]
    out = cc.draw_preview(imgs[0], pattern, c0, 'accepted', None, 'z %.3f m pitch %.1f deg ground err %.1f cm' % (med['z'], deg(med['pitch']), final))
    K.write_preview(prev, out)
    return 0 if final < GROUND_OK_CM else 1


if __name__ == '__main__':
    sys.exit(main())
