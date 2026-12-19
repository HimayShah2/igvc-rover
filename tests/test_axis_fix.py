"""Single-axis pose fixes (axis_fix.py): zone-edge fix, ramp-foot fix, pitch rise detector, estimator gate. Pure logic, no ROS."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_localization'))
from igvc_localization import axis_fix as af  # noqa: E402

MAP = os.path.join(os.path.dirname(__file__), '..', 'tools', 'real', 'routes', 'competition_2026_map.yaml')


@pytest.fixture(scope='module')
def fm():
    return af.load_fix_map(MAP)


def test_map_frame(fm):
    e = {x['name']: x for x in fm['edges']}
    assert e['start_exit']['axis'] == 'x' and e['start_exit']['pos'] == pytest.approx(1.0)       # drawing 2.5 - 1.5
    assert e['nav_entry']['pos'] == pytest.approx(3.0) and e['park_entry']['pos'] == pytest.approx(7.55)
    assert e['nav_top']['axis'] == 'y' and e['nav_top']['pos'] == pytest.approx(1.0)
    assert (e['start_exit']['lo'], e['start_exit']['hi']) == pytest.approx((-1.0, 1.0))
    assert {r['name']: r['pos'] for r in fm['ramps']}['ramp_foot_east'] == pytest.approx(7.0)


def test_edge_fix_corrects_x_only(fm):
    # true x = 0.0, estimate x = 0.4: the edge (x 1.0) is seen 1.0 m + half tape (far side) ahead
    r = af.edge_fix((0.4, 0.0, 0.0), 1.0 + 0.025, fm['edges'])
    assert r['axis'] == 'x' and r['name'] == 'start_exit'
    assert r['value'] == pytest.approx(0.0, abs=1e-6) and r['delta'] == pytest.approx(-0.4, abs=1e-6)


def test_edge_fix_with_heading(fm):
    yaw = math.radians(8)
    d = (1.0 - 0.0) / math.cos(yaw)                       # true pose x 0 -> edge at distance d along the heading
    r = af.edge_fix((0.3, 0.0, yaw), d + 0.025, fm['edges'])
    assert r['value'] == pytest.approx(0.0, abs=1e-6)


def test_edge_fix_y_edge(fm):
    # leaving NAV STOP heading 57 deg: the north line y = 1.0
    yaw = math.radians(57)
    true = (4.5, 0.2)
    d = (1.0 - true[1]) / math.sin(yaw)
    est = (true[0] + 0.1, true[1] - 0.3)
    r = af.edge_fix((est[0], est[1], yaw), d + 0.025, fm['edges'])
    assert r is not None and r['axis'] == 'y' and r['value'] == pytest.approx(true[1], abs=1e-6)


def test_edge_gate_rejects_far_mismatch(fm):
    # the measurement says the edge is 0.6 m closer than predicted by 1.2 m: outside the 0.8 m gate
    one = [e for e in fm['edges'] if e['name'] == 'start_exit']
    assert af.edge_fix((-0.2, 0.0, 0.0), 1.2 + 0.9, one) is None        # predicted 1.2 m, seen 2.1 m: 0.9 m off, gate 0.8
    assert af.edge_fix((-0.2, 0.0, 0.0), 1.2 + 0.7, one) is not None
    assert af.edge_fix((0.0, 0.0, 0.0), 0.2, one, gate_m=0.5) is None


def test_edge_ignores_oblique_and_off_span(fm):
    assert af.edge_fix((0.0, 0.0, math.radians(50)), 1.5, [e for e in fm['edges'] if e['name'] == 'start_exit']) is None
    assert af.edge_fix((0.0, 3.0, 0.0), 1.0, fm['edges']) is None                    # heading line passes far above the START box


def test_edge_ambiguity_is_refused():
    edges = [dict(name='a', axis='x', pos=1.0, lo=-1, hi=1, max_off_deg=25), dict(name='b', axis='x', pos=1.15, lo=-1, hi=1, max_off_deg=25)]
    assert af.edge_fix((0.0, 0.0, 0.0), 1.1, edges) is None


def test_ramp_fix_east_foot(fm):
    # driving west, true base x = 7.0 + 0.45 at the pitch edge, estimate 0.3 m ahead of the truth
    r = af.ramp_fix((7.15, 2.3, math.pi), fm['ramps'], 0.45)
    assert r['name'] == 'ramp_foot_east' and r['axis'] == 'x'
    assert r['value'] == pytest.approx(7.45) and r['delta'] == pytest.approx(0.3)


def test_ramp_fix_gate_heading_and_span(fm):
    assert af.ramp_fix((6.0, 2.3, math.pi), fm['ramps'], 0.45, gate_m=0.8) is None      # estimate 1.45 m from the foot: outside the gate
    assert af.ramp_fix((7.4, 2.3, 0.0), fm['ramps'], 0.45) is None                      # driving east: wrong direction for the east foot
    assert af.ramp_fix((7.4, 0.0, math.pi), fm['ramps'], 0.45) is None                  # y outside the ramp strip


def test_pitch_rise_needs_flat_then_sustained():
    p = af.PitchRise(on_deg=3.5, off_deg=1.5, flat_s=0.5, hold_s=0.15)
    t, fired = 0.0, []
    for _ in range(100):                                    # 1 s flat
        fired.append(p.update(t, 0.0)); t += 0.01
    for _ in range(30):                                     # 0.3 s at 7 deg
        fired.append(p.update(t, math.radians(7))); t += 0.01
    assert sum(fired) == 1


def test_pitch_rise_ignores_block_bump_and_start_on_slope():
    p = af.PitchRise()
    t = 0.0
    for _ in range(100):
        p.update(t, 0.0); t += 0.01
    fired = [p.update(t + 0.01 * k, math.radians(2.3)) for k in range(30)]      # 30 mm block: 2.3 deg max
    assert not any(fired)
    q = af.PitchRise()
    assert not any(q.update(0.01 * k, math.radians(7)) for k in range(100))      # never flat first: not armed


def test_estimator_gate():
    assert af.apply_axis_fix(0.4, 0.2, 210, 0.0, 99.0) == pytest.approx((0.0, 0.2, -0.4))      # x only, y untouched
    assert af.apply_axis_fix(0.4, 0.2, 211, 99.0, 0.5)[:2] == pytest.approx((0.4, 0.5))        # y only
    assert af.apply_axis_fix(0.4, 0.2, 99, 0.0, 0.0) is None                                    # not an axis fix
    with pytest.raises(ValueError):
        af.apply_axis_fix(0.4, 0.2, 212, 1.5, 0.0, gate_m=0.8)


# ---------------------------------------------------------------- side tape line (y fix)
import numpy as np  # noqa: E402

CAM = dict(width=640, height=360, hfov=1.4, cam_x=0.40, cam_z=0.30, pitch=0.611)


def _line_points(y_world_true, true_pose, x_from=0.2, x_to=3.5, w=0.05):
    """Mask pixels of a tape line y = y_world_true (width w) seen from the true pose, returned as the ground points the estimator pose would give."""
    pts = []
    for X in np.arange(x_from, x_to, 0.01):
        for dy in (-w / 2, 0.0, w / 2):
            # ground point in the TRUE base frame
            c, s = math.cos(true_pose[2]), math.sin(true_pose[2])
            bx = c * (X - true_pose[0]) + s * (y_world_true + dy - true_pose[1])
            by = -s * (X - true_pose[0]) + c * (y_world_true + dy - true_pose[1])
            uv = af.ground_pixel(bx, by, **CAM)
            if uv and 0 <= uv[0] < CAM['width'] and 0.12 * CAM['height'] <= uv[1] < CAM['height']:
                pts.append(uv)
    return np.array(pts)


def _measure(true_pose, est_pose, y_line=1.0):
    uv = _line_points(y_line, true_pose)
    if len(uv) < 20:
        return None                                   # the tape is outside the camera view (the bottom camera sees about +-0.7 m of lateral range)
    gx, gy, ok = af.pixel_ground(uv[:, 0], uv[:, 1], CAM['width'], CAM['height'], CAM['hfov'], CAM['cam_x'], CAM['cam_z'], CAM['pitch'])
    gx, gy = gx[ok], gy[ok]
    c, s = math.cos(est_pose[2]), math.sin(est_pose[2])
    return af.fit_side_line(est_pose[0] + c * gx - s * gy, est_pose[1] + s * gx + c * gy)


def test_pixel_ground_roundtrip():
    for X, Y in ((1.0, 0.0), (1.5, 0.5), (2.2, -0.8)):
        u, v = af.ground_pixel(X, Y, **CAM)
        gx, gy, ok = af.pixel_ground(np.array([u]), np.array([v]), CAM['width'], CAM['height'], CAM['hfov'], CAM['cam_x'], CAM['cam_z'], CAM['pitch'])
        assert ok[0] and gx[0] == pytest.approx(X, abs=1e-6) and gy[0] == pytest.approx(Y, abs=1e-6)


@pytest.mark.parametrize('dx,dy', [(0.5, 0.5), (-0.5, -0.5), (0.5, -0.5), (-0.5, 0.5)])
def test_side_line_fix_recovers_y_offset(fm, dx, dy):
    # true pose (dx, dy) inside the START box, the estimate says (0, 0): the line y = +1.0 (START top) or -1.0 is seen
    lines = fm['lines']
    best = None
    for yl in (1.0, -1.0):
        ln = _measure((dx, dy, 0.0), (0.0, 0.0, 0.0), yl)
        r = af.side_line_fix((0.0, 0.0, 0.0), ln, lines) if ln else None
        if r:
            best = r
            assert r['delta'] == pytest.approx(dy, abs=0.03), (yl, r)
    assert best is not None


def test_side_line_gate_and_yaw(fm):
    ln = _measure((0.0, 0.5, 0.0), (0.0, 0.0, 0.0), 1.0)          # true y 0.5: the line y = 1.0 is 0.5 m to the left
    assert ln is not None
    assert af.side_line_fix((0.0, 0.0, math.radians(20)), ln, fm['lines']) is None          # heading not along the line: refused
    off = dict(ln, y=ln['y'] + 0.9)                                                          # measured line 0.9 m from any known line
    assert af.side_line_fix((0.0, 0.0, 0.0), dict(off, y=1.0 + 0.9 + 3.0), fm['lines']) is None
    assert af.side_line_fix((0.0, 0.0, 0.0), None, fm['lines']) is None


def test_side_line_ignores_across_line_and_noise():
    rng = np.random.default_rng(1)
    wx, wy = rng.uniform(0.5, 3.0, 300), rng.uniform(-1.0, 1.0, 300)
    assert af.fit_side_line(wx, wy) is None                                                  # scattered pixels: no line
    wy2 = np.full(300, 1.2) + rng.normal(0, 0.003, 300)
    wx2 = np.full(300, 2.0)
    assert af.fit_side_line(wx2, wy2) is None                                                # a line ACROSS x (a point cloud of zero length along x)


def test_estimator_accepts_side_id():
    assert af.apply_axis_fix(0.0, 0.0, 214, 9.0, 0.4)[:2] == pytest.approx((0.0, 0.4))


def test_optional_fix_map_and_pose_fix_node_accept_none():
    for off in ('', '  ', None, 'none', 'OFF', 'false', '0'):
        res = af.load_optional_fix_map(off)
        assert res == {'edges': [], 'ramps': [], 'lines': []}
    assert len(af.load_optional_fix_map(MAP)['edges']) > 0

    rclpy = pytest.importorskip('rclpy')
    from igvc_localization.pose_fix_node import PoseFixNode
    if rclpy.ok():
        rclpy.shutdown()
    rclpy.init(args=['--ros-args', '-p', 'fix_map_file:=none'])
    try:
        node = PoseFixNode()
        assert node.map == {'edges': [], 'ramps': [], 'lines': []}
        node.destroy_node()
    finally:
        if rclpy.ok():
            rclpy.shutdown()


def test_rover_bringup_launch_top_camera_and_map_gated_axis_fixes():
    import importlib.util
    import launch
    from launch.actions import DeclareLaunchArgument

    rb_path = os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_bringup', 'launch', 'rover_bringup.launch.py')
    spec = importlib.util.spec_from_file_location('rover_bringup_test', rb_path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    ld = mod.generate_launch_description()
    ctx = launch.LaunchContext()
    for e in ld.entities:
        if isinstance(e, DeclareLaunchArgument):
            e.visit(ctx)
    assert ctx.launch_configurations['top_camera_usb'] == 'true'
    # Locate the down_camera / zone_detect expressions passed to sensors.launch.py & zone_edge_node
    ctx.launch_configurations['map_file'] = 'none'
    ctx.launch_configurations['axis_fixes'] = 'true'
    sensors_act = [
        e for e in ld.entities
        if type(e).__name__ == 'IncludeLaunchDescription'
        and any(k == 'top_camera_usb' for k, _ in e.launch_arguments)
    ][0]
    val = lambda v: (v[0] if isinstance(v, (list, tuple)) else v).perform(ctx)
    args_none = {k: val(v) for k, v in sensors_act.launch_arguments}
    assert args_none['top_camera_usb'] == 'true'
    assert args_none['down_camera'] == 'false'

    ctx.launch_configurations['map_file'] = MAP
    args_map = {k: val(v) for k, v in sensors_act.launch_arguments}
    assert args_map['down_camera'] == 'true'
