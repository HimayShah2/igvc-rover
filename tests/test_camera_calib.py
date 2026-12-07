"""Camera calibration: intrinsics and mount recovery from synthetic checkerboard images of a known camera, the GroundProjector
undistortion, the YAML round trip and the two command line tools (offline mode)."""
import math
import os
import sys

import cv2
import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, os.path.dirname(__file__))
sys.path.insert(0, os.path.join(ROOT, 'tools', 'calibration'))
sys.path.insert(0, os.path.join(ROOT, 'src', 'igvc_perception', 'igvc_perception'))

import camera_calib as cc            # noqa: E402
import camera_intrinsics as CI       # noqa: E402
import camera_mount as CM            # noqa: E402
from camera_synth import Board, camera_Rt, render, SQ     # noqa: E402
from lane_geometry import GroundProjector                 # noqa: E402

SIZE = (640, 360)
TRUE = dict(fx=455.0, fy=455.0, cx=322.0, cy=178.0)
DIST = np.array([-0.28, 0.09, 0.0006, -0.0004, -0.02])
K = np.array([[TRUE['fx'], 0, TRUE['cx']], [0, TRUE['fy'], TRUE['cy']], [0, 0, 1.0]])
PATTERN = (9, 6)

_cache = {}


def _views():
    """22 poses of a board held in front of the camera (camera looks along +x of the world; the board lies in z = 0 and the camera is above it)."""
    if 'v' in _cache:
        return _cache['v']
    rs = np.random.RandomState(3)
    out = []
    for i in range(36):
        z = rs.uniform(0.35, 0.75)
        yaw = rs.uniform(-0.5, 0.5)
        pitch = rs.uniform(0.75, 1.75)
        roll = rs.uniform(-0.4, 0.4)
        d = z / math.tan(pitch)                               # ground distance of the optical axis hit
        ox, oy = rs.uniform(-0.12, 0.12), rs.uniform(-0.12, 0.12)    # the board is off the image centre
        bx, by = d * math.cos(yaw) + ox, d * math.sin(yaw) + oy
        R, t = camera_Rt(0.0, 0.0, z, yaw, pitch, roll)
        out.append(render(Board(bx, by), SIZE, K, DIST, R, t, blur=0.6, noise=0.8, seed=i))
    _cache['v'] = out
    return out


def _collect(imgs):
    col = cc.ViewCollector(SIZE, PATTERN, min_sharp=5.0, min_dist=0.03)
    for im in imgs:
        col.offer(im)
    return col


def test_intrinsics_recovered_within_2_percent():
    col = _collect(_views())
    assert len(col.views) >= 14, 'only %d views detected' % len(col.views)
    res = cc.calibrate(col.views, SIZE, PATTERN, SQ)
    intr = res['intr']
    assert res['rms'] < 0.5
    assert abs(intr.fx - TRUE['fx']) / TRUE['fx'] < 0.02
    assert abs(intr.fy - TRUE['fy']) / TRUE['fy'] < 0.02
    assert abs(intr.cx - TRUE['cx']) < 6 and abs(intr.cy - TRUE['cy']) < 6
    assert abs(intr.dist[0] - DIST[0]) < 0.08
    hf, vf, df = cc.measured_fov(intr)
    t_hf, t_vf, t_df = cc.measured_fov(cc.Intrinsics(SIZE[0], SIZE[1], TRUE['fx'], TRUE['fy'], TRUE['cx'], TRUE['cy'], DIST))
    assert abs(hf - t_hf) < math.radians(1.5) and abs(vf - t_vf) < math.radians(1.5) and abs(df - t_df) < math.radians(2.0)
    _cache['intr'] = intr


def test_collector_rejects_duplicates_blur_and_missing_board():
    im = _views()[0]
    col = cc.ViewCollector(SIZE, PATTERN, min_sharp=5.0, min_dist=0.05)
    assert col.offer(im)[0] == 'accepted'
    assert col.offer(im)[0] == 'duplicate'
    assert col.offer(np.full_like(im, 128))[0] == 'no_board'
    blur = cv2.GaussianBlur(im, (0, 0), 3.0)
    col2 = cc.ViewCollector(SIZE, PATTERN, min_sharp=60.0, min_dist=0.05)
    st = col2.offer(blur)[0]
    assert st in ('blurry', 'no_board')
    assert col.cover.sum() == 1 and 'empty cells' in col.coverage_text()


def _mount_case(x, y, z, yaw, pitch, roll, bx, by, sq=SQ, intr=None):
    R, t = camera_Rt(x, y, z, yaw, pitch, roll)
    img = render(Board(bx, by, sq), SIZE, K, DIST, R, t, blur=0.6, noise=1.0)
    intr = intr or cc.Intrinsics(SIZE[0], SIZE[1], TRUE['fx'], TRUE['fy'], TRUE['cx'], TRUE['cy'], DIST)
    c = cc.find_board(cc.to_gray(img), PATTERN)
    assert c is not None, 'board not detected'
    return img, c, intr


def test_mount_recovered_bottom_camera():
    # bottom camera of the sim: 0.40 ahead, 0.30 high, 35 deg nose down; a small roll and yaw as a real mount would have
    truth = dict(x=0.40, y=0.01, z=0.30, yaw=0.02, pitch=0.611, roll=0.015)
    img, c, intr = _mount_case(bx=0.80, by=0.0, **truth)
    m = cc.solve_mount(c, intr, PATTERN, SQ, 0.80, 0.0)
    assert m is not None
    assert abs(m['z'] - truth['z']) < 0.01
    assert abs(math.degrees(m['pitch'] - truth['pitch'])) < 0.5
    assert abs(math.degrees(m['roll'] - truth['roll'])) < 0.7
    assert abs(math.degrees(m['yaw'] - truth['yaw'])) < 0.7
    assert abs(m['x'] - truth['x']) < 0.02 and abs(m['y'] - truth['y']) < 0.02


def test_mount_recovered_top_camera_flat_board_far():
    truth = dict(x=0.325, y=0.0, z=0.40, yaw=0.0, pitch=0.08 + 0.45, roll=0.0)       # tilted down for the test so the floor is in view
    img, c, intr = _mount_case(bx=1.15, by=0.05, sq=0.05, **truth)      # a 50 mm board: 25 mm squares are too small 1.1 m away
    m = cc.solve_mount(c, intr, PATTERN, 0.05, 1.15, 0.05)
    assert m is not None and m['rms_px'] < 0.5
    assert abs(m['z'] - truth['z']) < 0.01
    assert abs(math.degrees(m['pitch'] - truth['pitch'])) < 0.5


def test_mount_with_calibrated_intrinsics_from_test_one():
    intr = _cache.get('intr')
    if intr is None:
        col = _collect(_views())
        intr = cc.calibrate(col.views, SIZE, PATTERN, SQ)['intr']
    truth = dict(x=0.40, y=0.0, z=0.30, yaw=0.0, pitch=0.611, roll=0.0)
    img, c, _ = _mount_case(bx=0.80, by=0.0, **truth)
    m = cc.solve_mount(c, intr, PATTERN, SQ, 0.80, 0.0)
    # the principal point of a 640 x 360 calibration is weak (about 1 px in cy = 0.13 deg of pitch): 1 deg here, 0.5 deg with the true intrinsics above
    assert abs(m['z'] - truth['z']) < 0.01 and abs(math.degrees(m['pitch'] - truth['pitch'])) < 1.0


def test_ground_check_is_small_with_the_true_mount_and_large_with_a_wrong_one():
    truth = dict(x=0.40, y=0.0, z=0.30, yaw=0.0, pitch=0.611, roll=0.0)
    img, c, intr = _mount_case(bx=0.80, by=0.0, **truth)
    hfov = 2 * math.atan(SIZE[0] / 2 / TRUE['fx'])
    good = GroundProjector(width=SIZE[0], height=SIZE[1], hfov=hfov, cam_x=0.40, cam_y=0.0, cam_z=0.30, pitch=0.611, intrinsics=intr)
    e = cc.ground_errors(c, good, PATTERN, SQ, 0.80, 0.0, False)
    assert e['n'] == 54 and e['mean_cm'] < 1.0, e
    bad = GroundProjector(width=SIZE[0], height=SIZE[1], hfov=hfov, cam_x=0.40, cam_y=0.0, cam_z=0.30, pitch=0.611 + 0.05, intrinsics=intr)
    assert cc.ground_errors(c, bad, PATTERN, SQ, 0.80, 0.0, False)['mean_cm'] > 2.0
    ideal = GroundProjector(width=SIZE[0], height=SIZE[1], hfov=hfov, cam_x=0.40, cam_y=0.0, cam_z=0.30, pitch=0.611)   # ignores the distortion
    assert cc.ground_errors(c, ideal, PATTERN, SQ, 0.80, 0.0, False)['mean_cm'] > e['mean_cm']


def test_ground_projector_undistortion_round_trip_and_default_unchanged():
    intr = cc.Intrinsics(SIZE[0], SIZE[1], TRUE['fx'], TRUE['fy'], TRUE['cx'], TRUE['cy'], DIST)
    p = GroundProjector(width=SIZE[0], height=SIZE[1], cam_x=0.4, cam_z=0.3, pitch=0.611, intrinsics=intr)
    for x, y in [(0.9, 0.0), (1.2, 0.3), (1.0, -0.4), (1.6, 0.5)]:
        u, v, ok = p.ground_to_pixel(x, y)
        assert ok, (x, y)
        gx, gy = p.pixel_to_ground(float(u), float(v))
        assert abs(gx - x) < 2e-3 and abs(gy - y) < 2e-3
    # zero distortion = the ideal pinhole with the same K
    z = cc.Intrinsics(SIZE[0], SIZE[1], 400.0, 400.0, SIZE[0] / 2.0, SIZE[1] / 2.0)
    pz = GroundProjector(width=SIZE[0], height=SIZE[1], cam_x=0.4, cam_z=0.3, pitch=0.5, intrinsics=z)
    hf = 2 * math.atan((SIZE[0] / 2.0) / 400.0)
    p0 = GroundProjector(width=SIZE[0], height=SIZE[1], hfov=hf, cam_x=0.4, cam_z=0.3, pitch=0.5)
    a, b = pz.ground_to_pixel(1.0, 0.2), p0.ground_to_pixel(1.0, 0.2)
    assert all(np.allclose(x, y) for x, y in zip(a, b))
    # a bird's-eye view builds with distortion (the node path)
    p.make_bev(x_min=0.55, x_max=2.1)
    out = p.to_bev(render(Board(1.0, 0.0), SIZE, K, DIST, *camera_Rt(0.4, 0, 0.3, 0, 0.611, 0)))
    assert out.shape[:2] == p.bev['map_u'].shape and out.max() > 0
    # a calibration at another image size is scaled
    q = GroundProjector(width=320, height=180, cam_x=0.4, cam_z=0.3, pitch=0.611, intrinsics=intr)
    assert abs(q.fx - TRUE['fx'] / 2) < 1e-9


def test_yaml_round_trip(tmp_path):
    intr = cc.Intrinsics(SIZE[0], SIZE[1], TRUE['fx'], TRUE['fy'], TRUE['cx'], TRUE['cy'], DIST)
    f = str(tmp_path / 'cam.yaml')
    cc.save_intrinsics(f, 'cam', intr, rms=0.3, extra={'views': 20})
    back = cc.load_intrinsics(f)
    assert back.w == 640 and abs(back.fx - 455.0) < 1e-9 and np.allclose(back.dist, DIST)
    import yaml
    d = yaml.safe_load(open(f))
    assert d['distortion_model'] == 'plumb_bob' and len(d['camera_matrix']['data']) == 9 and d['projection_matrix']['cols'] == 4


def test_command_line_tools_offline(tmp_path):
    imgs = _views()[:26]
    folder = tmp_path / 'frames'
    folder.mkdir()
    for i, im in enumerate(imgs):
        cv2.imwrite(str(folder / ('f%02d.png' % i)), im)
    out = str(tmp_path / 'intr.yaml')
    rc = CI.main(['--camera', 'bottom', '--images', str(folder), '--views', '40', '--min-views', '10', '--min-sharp', '5', '--min-diff', '0.03',
                  '--out', out, '--preview', str(tmp_path / 'p.png')])
    assert rc == 0 and os.path.exists(out)
    assert abs(cc.load_intrinsics(out).fx - TRUE['fx']) / TRUE['fx'] < 0.02
    assert os.path.exists(str(tmp_path / 'p.png'))
    img, c, intr = _mount_case(bx=0.80, by=0.0, x=0.40, y=0.0, z=0.30, yaw=0.0, pitch=0.611, roll=0.0)
    f = str(tmp_path / 'floor.png')
    cv2.imwrite(f, img)
    rc = CM.main(['--camera', 'bottom', '--board-x', '0.80', '--image', f, '--intrinsics', out, '--preview', str(tmp_path / 'm.png')])
    assert rc == 0
    assert CM.main(['--camera', 'bottom', '--board-x', '0.8', '--image', f, '--intrinsics', str(tmp_path / 'missing.yaml')]) == 2
