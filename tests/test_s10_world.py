"""S10 generated world (pure): ramp angles, widths, roof height and wall gap in the SDF written by s10_ramp_sweep.build_world. No Gazebo."""
import importlib.util
import math
import os
import xml.etree.ElementTree as ET

_P = os.path.join(os.path.dirname(__file__), '..', 'tools', 'validation', 'robust', 's10_ramp_sweep.py')
_spec = importlib.util.spec_from_file_location('s10_ramp_sweep', _P)
s10 = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(s10)


def _models(tmp_path, only=None):
    path, infos = s10.build_world(only, out_dir=str(tmp_path))
    world = ET.parse(path).getroot().find('world')
    return {m.get('name'): m for m in world.findall('model')}, dict(infos)


def _pose(m):
    return [float(v) for v in m.findtext('pose').split()]


def _size(m):
    return [float(v) for v in m.findtext('link/collision/geometry/box/size').split()]


def test_sweep_ramp_angles_and_widths(tmp_path):
    models, infos = _models(tmp_path)
    for a in s10.ANGLES:
        up, down, plat = models['s10_ramp%d_up' % a], models['s10_ramp%d_down' % a], models['s10_ramp%d_plateau' % a]
        assert abs(math.degrees(-_pose(up)[4]) - a) < 0.01          # pitch about +y is minus the slope of a ramp that rises along +x
        assert abs(math.degrees(_pose(down)[4]) - a) < 0.01
        for m in (up, down, plat):
            assert abs(_size(m)[1] - 1.22) < 1e-6
        # the slab top surface rises SWEEP_H over the ramp run
        sx, sy, sz = _size(up); px, py, pz, _, pitch, _ = _pose(up)
        a_rad = -pitch
        top_mid_z = pz + sz / 2 * math.cos(a_rad)
        assert abs(top_mid_z - s10.SWEEP_H / 2) < 1e-3
        assert abs(sx * math.sin(a_rad) - s10.SWEEP_H) < 1e-3
        assert abs(infos['ramp %d deg' % a]['xr'] * math.tan(a_rad) - s10.SWEEP_H) < 1e-4


def test_lanes_do_not_overlap(tmp_path):
    _, infos = _models(tmp_path)
    ys = sorted(i['yc'] for i in infos.values())
    assert all(b - a >= 5.0 for a, b in zip(ys, ys[1:]))


def test_underpass_geometry(tmp_path):
    models, infos = _models(tmp_path)
    for c in s10.ROOFS:
        info = infos['underpass roof %.2f m' % c]
        tag = 'under%d' % round(c * 100)
        down, up, roof = models['s10_%s_down' % tag], models['s10_%s_up' % tag], models['s10_%s_roof' % tag]
        assert abs(math.degrees(_pose(down)[4]) - 39.0) < 0.01 and abs(math.degrees(-_pose(up)[4]) - 39.0) < 0.01
        assert abs(_size(down)[1] - 1.22) < 1e-6 and abs(_size(up)[1] - 1.22) < 1e-6
        rx, ry, rz = _pose(roof)[:3]
        assert abs((rz - _size(roof)[2] / 2) - c) < 1e-6              # roof underside = clearance above the channel floor (z = 0)
        # inner faces of the two wall rows are 1.22 m apart
        wl = [m for n, m in models.items() if n.startswith('underpass_wall_%s_L_' % tag)]
        wr = [m for n, m in models.items() if n.startswith('underpass_wall_%s_R_' % tag)]
        assert wl and len(wl) == len(wr)
        inner_l = min(_pose(m)[1] - _size(m)[1] / 2 for m in wl)
        inner_r = max(_pose(m)[1] + _size(m)[1] / 2 for m in wr)
        assert abs((inner_l - inner_r) - 1.22) < 1e-6
        assert all(_size(m)[0] <= 1.0 + 1e-6 for m in wl + wr)        # short pieces: common.clearance only looks 3 m around the rover
        # the ramp drop is 8 ft over a run of 8 ft / tan(39 deg)
        assert abs(info['height'] - 8 * 0.3048) < 1e-6
        assert abs(info['xr'] * math.tan(math.radians(39.0)) - info['height']) < 1e-6


def test_roof_gap_and_flip_helpers():
    flat = dict(t=0, x=1.0, y=0.0, z=0.2, yaw=0.0, roll=0.0, pitch=0.0)
    roof = dict(x0=0.0, x1=3.0, y0=-1.0, y1=1.0, z0=0.70)
    g = s10.roof_gap([flat], roof, z_flat=0.2)
    assert abs(g - (0.70 - 0.635)) < 1e-9
    assert s10.roof_gap([dict(flat, x=5.0)], roof, 0.2) is None
    assert s10.up_z(0.0, math.radians(50)) > s10.FLIP_UPZ and s10.up_z(math.radians(80), 0.0) < s10.FLIP_UPZ
