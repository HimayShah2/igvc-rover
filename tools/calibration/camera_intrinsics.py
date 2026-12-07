#!/usr/bin/env python3
"""Intrinsic calibration of one camera with a checkerboard (cv2.calibrateCamera).

  python3 tools/calibration/camera_intrinsics.py --camera bottom
  python3 tools/calibration/camera_intrinsics.py --camera top --views 30
  python3 tools/calibration/camera_intrinsics.py --camera top --images /path/to/folder_of_png   (offline, no ROS)

Hold the printed board (docs/bringup/checkerboard_9x6_25mm.png, 9 x 6 inner corners, 25 mm squares) in front of the camera and move it:
near and far, left and right, up and down, tilted both ways. The script keeps only sharp frames whose board pose differs from every kept one.
It writes a camera_info YAML (src/igvc_description/config/camera_<top|bottom>_intrinsics.yaml) and prints the values for robot_geometry.yaml.
Exit code: 0 = calibrated and saved, 1 = not enough good views or the error is too large (nothing saved), 2 = no image / bad request.
"""
import argparse
import glob
import math
import os
import signal
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import calib_common as K  # noqa: E402
cc = K.cc
import cv2  # noqa: E402

RMS_GOOD, RMS_MAX = 0.5, 1.0
_stop = False


def _on_signal(*_):
    global _stop
    _stop = True


def report(res, cam, size, pattern, args, saved):
    intr = res['intr']
    hf, vf, df = cc.measured_fov(intr)
    deg = math.degrees
    print()
    print('=' * 64)
    print('RESULT %s  (%d x %d px, %d views used, %d dropped as outliers)' % (cam['role'], size[0], size[1], len(res['used']), len(res['dropped'])))
    print('RMS reprojection error: %.3f px   (good: < %.1f, usable: < %.1f)' % (res['rms'], RMS_GOOD, RMS_MAX))
    print('worst single view: %.3f px' % max(res['errors']))
    print('fx = %.2f  fy = %.2f  cx = %.2f  cy = %.2f   (image centre would be %.1f, %.1f)' % (intr.fx, intr.fy, intr.cx, intr.cy, size[0] / 2.0, size[1] / 2.0))
    print('distortion k1 k2 p1 p2 k3 = ' + ' '.join('%.5f' % x for x in intr.dist))
    print('measured field of view: horizontal %.1f deg  vertical %.1f deg  diagonal %.1f deg' % (deg(hf), deg(vf), deg(df)))
    if abs(intr.fx - intr.fy) / intr.fx > 0.03:
        print('WARNING: fx and fy differ by more than 3 percent: non-square pixels or a bad calibration.')
    if abs(intr.cx - size[0] / 2.0) > 0.08 * size[0] or abs(intr.cy - size[1] / 2.0) > 0.08 * size[1]:
        print('WARNING: the principal point is far from the image centre: check the views (more tilt variety) or the lens.')
    verdict = 'PASS' if res['rms'] < RMS_GOOD else ('WARN (usable)' if res['rms'] < RMS_MAX else 'FAIL')
    print('verdict: %s' % verdict)
    print()
    print('Paste into src/igvc_description/config/robot_geometry.yaml (real rover):')
    p = cam['prefix']
    print('  %swidth_px: %d' % (p, size[0]))
    print('  %sheight_px: %d' % (p, size[1]))
    print('  %shfov: %.4f       # rad = 2 atan((width / 2) / fx), the formula of the lane projector' % (p, cc.hfov_for_yaml(intr)))
    if cam is K.CAMERAS['top']:
        print('  camera_focal_px: %.1f' % intr.fx)
    print('  (camera_hfov of the top camera also sets the Gazebo camera: leave it as it is when you run the simulator.)')
    print()
    if saved:
        print('Saved: %s' % saved)
        print('To use it in the lane estimator set the parameter %s = %s (lane_estimator_node, restart needed).' % (cam['lane_param'], saved))
    print('This calibration holds only for the image size %d x %d: run the camera at the same size.' % size)
    print('=' * 64)


def frames_from_dir(path):
    files = sorted(glob.glob(os.path.join(path, '*.png')) + glob.glob(os.path.join(path, '*.jpg')))
    for f in files:
        yield cv2.imread(f)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    K.common_args(ap)
    ap.add_argument('--views', type=int, default=25, help='good, different views to collect before it calibrates')
    ap.add_argument('--min-views', type=int, default=12, help='fewest views accepted when you press Stop or the time runs out')
    ap.add_argument('--min-sharp', type=float, default=15.0, help='frames with a lower Laplacian variance in the board box are rejected as blurry')
    ap.add_argument('--min-diff', type=float, default=0.07, help='frames closer than this (board position, size, tilt) to a kept view are rejected as duplicates')
    ap.add_argument('--timeout', type=float, default=900.0, help='seconds before it calibrates with the views it has')
    ap.add_argument('--fix-k3', action='store_true', help='keep k3 at 0 (use when the lens is not very wide and k3 comes out wild)')
    ap.add_argument('--out', default='', help='output YAML (default: the file of the camera in src/igvc_description/config)')
    ap.add_argument('--images', default='', help='offline: folder of PNG / JPG frames instead of a topic')
    ap.add_argument('--no-save', action='store_true', help='print only, write no YAML')
    a = ap.parse_args(argv)
    cam = K.CAMERAS[a.camera]
    pattern = (a.cols, a.rows)
    prev = a.preview or K.preview_path(a.camera, 'intrinsics')
    topic = a.topic or cam['topic']
    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    grab = None
    if a.images:
        src = frames_from_dir(a.images)
    else:
        try:
            grab = K.Grabber(topic, 'camera_intrinsics_%s' % a.camera)
        except Exception as e:
            print('ERROR: cannot start ROS (%s). Source /opt/ros/jazzy/setup.bash and the workspace.' % e)
            return 2

        def _gen():
            while True:
                yield grab.next(2.0)
        src = _gen()
    print('Camera %s, topic %s, board %d x %d inner corners, square %.1f mm. Collecting %d views (Stop = use what we have, minimum %d).' % (
        a.camera, topic if not a.images else a.images, a.cols, a.rows, a.square * 1000, a.views, a.min_views))
    col = None
    t0 = time.time()
    last_status = 0.0
    no_frame = 0
    try:
        for img in src:
            if _stop or time.time() - t0 > a.timeout:
                print('Stopping the collection (%s).' % ('stop requested' if _stop else 'time out'))
                break
            if img is None:
                no_frame += 1
                if grab is not None and no_frame in (1, 5):
                    print('No image from %s yet ...' % topic)
                if grab is not None and no_frame >= 10:
                    print('ERROR: no image on %s for 20 s. Is the camera driver running? (ros2 topic hz %s)' % (topic, topic))
                    return 2
                continue
            no_frame = 0
            if col is None:
                size = (img.shape[1], img.shape[0])
                col = cc.ViewCollector(size, pattern, min_sharp=a.min_sharp, min_dist=a.min_diff)
            status, c, detail = col.offer(img)
            now = time.time()
            if status == 'accepted':
                print('view %d / %d accepted (sharpness %.0f)' % (len(col.views), a.views, detail), flush=True)
                print('coverage of the image (board centre, rows = top to bottom):\n' + col.coverage_text(), flush=True)
            elif now - last_status > 3.0:
                hint = {'no_board': 'no full board found: show all %d x %d corners, no glare, no cut-off edge' % pattern,
                        'blurry': 'blurry: hold the board still / more light',
                        'duplicate': 'too similar to a kept view: move or tilt the board'}[status]
                print('waiting: %s  (kept %d / %d)' % (hint, len(col.views), a.views), flush=True)
                last_status = now
            K.write_preview(prev, cc.draw_preview(img, pattern, c, status, col, '%d/%d views' % (len(col.views), a.views)))
            if len(col.views) >= a.views:
                break
            if grab is not None:
                time.sleep(0.15)
    finally:
        if grab is not None:
            grab.close()
    if col is None or len(col.views) == 0:
        print('ERROR: no usable image. Rejected: %s' % (col.rejected if col else 'no frames'))
        return 2
    print('Collected %d views. Rejected frames: %s' % (len(col.views), col.rejected))
    if len(col.views) < a.min_views:
        print('ERROR: only %d good views, need at least %d. Run it again and move the board more (tilt, near, far, corners of the image).' % (len(col.views), a.min_views))
        return 1
    if int((col.cover == 0).sum()) > 3:
        print('WARNING: the board was never in %d of %d image cells: the distortion at the image edge is a guess. Repeat with the board near the edges.' % (
            int((col.cover == 0).sum()), col.cover.size))
    print('Calibrating ...', flush=True)
    res = cc.calibrate(col.views, col.size, pattern, a.square, fix_k3=a.fix_k3)
    saved = ''
    if res['rms'] < RMS_MAX and not a.no_save:
        out = a.out or cam['file']
        cc.save_intrinsics(out, cam['name'], res['intr'], res['rms'], {
            'board': '%dx%d inner corners, %.1f mm' % (a.cols, a.rows, a.square * 1000), 'views': len(res['used']), 'date': time.strftime('%Y-%m-%d %H:%M')})
        saved = out
    report(res, cam, col.size, pattern, a, saved)
    if res['rms'] >= RMS_MAX:
        print('FAIL: RMS error %.2f px is too large: nothing was saved. Check the board is flat, the square size is right (--square), and repeat.' % res['rms'])
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
