"""Grand finale maps (tools/sim/finale_maps.py), the noise / weather relay (igvc_simulation/sim_noise.py) and the dataset labels."""
import math
import os
import re
import shutil
import subprocess
import sys

import numpy as np
import pytest
import yaml

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
for p in ('tools/sim', 'tools/validation/robust', 'src/igvc_simulation'):
    sys.path.insert(0, os.path.join(ROOT, p))
import finale_maps as FM                  # noqa: E402
import finale_labels as FL                # noqa: E402
from igvc_simulation import sim_noise     # noqa: E402

SEEDS = (0, 1, 2)


@pytest.fixture(scope='module')
def built():
    return {(c, s): FM.build(c, s) for s in SEEDS for c in FM.cases()}


def gz_check(text, tmp_path, name):
    if not shutil.which('gz'):
        pytest.skip('gz not on PATH (source /opt/ros/jazzy/setup.bash)')
    p = tmp_path / name
    p.write_text(text)
    r = subprocess.run(['gz', 'sdf', '-k', str(p)], capture_output=True, text=True, timeout=120)
    assert 'Valid.' in r.stdout, f'{name}: {r.stdout}{r.stderr}'


def test_every_world_parses(built, tmp_path):
    for (c, s), L in built.items():
        gz_check(L.world_text(), tmp_path, FM.stem(c, s) + '.sdf')


def test_waypoints_inside_boundary_and_route_passable(built):
    for key, L in built.items():
        x0, y0, x1, y1 = L.boundary()
        pts = list(L.wps) + [w for v in L.branches.values() for w in v] + [w for a in L.alternates for w in a['waypoints']]
        assert all(x0 < w[0] < x1 and y0 < w[1] < y1 for w in pts), key
        assert not any('BLOCKED' in e for e in L.impossible), (key, L.impossible)
        assert L.reachable() is None, key            # no item (and no building) closes every way through
        assert any(o[1].startswith('perimeter') for o in L.statics)


def test_nothing_solid_at_the_start(built):
    for key, L in built.items():
        assert min(FM.solid_dist((0.0, 0.0), o) for o in L.statics) > FM.FOOT_W / 2, key


def test_route_files_load(built, tmp_path):
    for (c, s), L in built.items():
        r = yaml.safe_load(L.route_text())
        assert len(r['waypoints']) == len(L.wps)
        m = yaml.safe_load(L.map_text())
        assert len(m['boundary']) == 4 and yaml.safe_load(L.landmarks_text())['origin'] == [0.0, 0.0]


def test_poles_are_at_least_8_cm(built):
    assert 2 * FM.POLE_R >= 0.08
    for L in built.values():
        # posts, trunks, posts of shelters; payload pedestals and 5 cm bollard radius are >= 4 cm radius as well
        radii = [o[4] for o in L.statics if o[0] == 'circle']
        assert not radii or min(radii) >= 0.04


def test_same_seed_same_world():
    for c in ('F2', 'F3', 'F6b'):
        a, b = FM.build(c, 5), FM.build(c, 5)
        assert a.world_text() == b.world_text() and a.route_text() == b.route_text()
        assert a.world_text() != FM.build(c, 6).world_text()


@pytest.mark.parametrize('family', FM.FAMILIES)
def test_every_layout_family(family, tmp_path):
    for c in ('F2', 'F6b', 'F9'):
        L = FM.build(c, 0, family=family)
        assert L.reachable() is None, (c, family, L.impossible)
    gz_check(L.world_text(), tmp_path, f'{family}.sdf')


@pytest.mark.parametrize('weather', FM.WEATHERS)
def test_weather_variants(weather, tmp_path):
    L = FM.build('F2', 0, weather=weather)
    text = L.world_text()
    gz_check(text, tmp_path, 'w.sdf')
    mu = float(re.search(r'name="ground_plane".*?<mu>([\d.]+)</mu>', text, re.S).group(1))
    assert mu == (FM.RAIN_MU[sim_noise.weather_parts(weather)[0]] if 'rain' in weather else 0.9)
    assert sim_noise.weather_parts(weather) is not None
    assert bool(sim_noise.relayed_topics('low', weather)) == (weather != 'clear')


@pytest.mark.parametrize('lighting', sorted(FM.LIGHTING))
def test_lighting_variants(lighting, tmp_path):
    L = FM.build('F2', 0, light=lighting)
    gz_check(L.world_text(), tmp_path, 'l.sdf')
    assert ('type="point"' in L.world_text()) == (lighting in FM.LAMPS)


def test_textures_exist_and_qr_reads_or_not(built):
    import cv2
    names = set()
    for L in built.values():
        names |= set(re.findall(r'\.\./textures/([\w.]+)', L.world_text()))
    assert names and all(os.path.exists(os.path.join(FM.TEXTURES, n)) for n in names), names
    det = cv2.QRCodeDetector()
    read = lambda n: det.detectAndDecode(cv2.copyMakeBorder(cv2.imread(os.path.join(FM.TEXTURES, n)), 40, 40, 40, 40, cv2.BORDER_CONSTANT, value=(255, 255, 255)))[0]
    assert read('b3_qr_left.png') == 'route=LEFT'
    assert read('finale_qr_corrupt.png') == ''


def test_noise_never_below_baseline():
    low = sim_noise.values('low')
    assert low['lidar_std'] == 0.015 and low['cam_std'] == 0.007 and low['gyro_std'] == 0.0002 and low['accel_std'] == 0.017
    for level in ('nominal', 'high'):
        v = sim_noise.values(level)
        assert all(v[k] >= low[k] for k in v if k != 'flow_quality')
        assert v['flow_quality'] <= low['flow_quality']          # lower quality = more noise
    assert sim_noise.relayed_topics('low') == {} and sim_noise.flow_params('low') == {}
    with pytest.raises(ValueError):
        sim_noise.values('off')


def test_relay_noise_and_weather():
    r = np.full(20000, 9.5)
    out = sim_noise.corrupt_ranges(r, 'low', np.random.default_rng(1))
    assert np.array_equal(out, r)
    fog = sim_noise.corrupt_ranges(r, 'low', np.random.default_rng(1), weather='fog_dense')
    assert np.isinf(fog).mean() > 0.9                             # 9.5 m is beyond the dense-fog range
    rain = sim_noise.corrupt_ranges(r, 'low', np.random.default_rng(1), weather='rain_heavy')
    assert 0.03 < np.isinf(rain).mean() < 0.07 and 0.008 < (rain < 2.1).mean() < 0.025
    img = np.zeros((360, 640, 3), np.uint8)
    hazy = sim_noise.weather_image(img, 'fog_dense', np.random.default_rng(1))
    assert hazy[0].mean() > hazy[-1].mean() > 0
    assert sim_noise.weather_image(img, 'clear', np.random.default_rng(1)) is img


def test_label_projection_known_pose():
    cam = dict(x=0.2, y=0.0, z=0.4, roll=0.0, pitch=0.0, yaw=0.0, f=400.0, w=640, h=360)
    pose = (1.0, 2.0, 0.0, math.pi / 2, 0.0, 0.0)                 # rover at (1, 2) looking along +y
    face = dict(x=1.0, y=4.2, z=0.4, yaw=math.pi / 2, w=0.4, h=0.4)    # 2.0 m ahead of the camera, facing back
    u0, v0, u1, v1, dist = FL.label_face(face, pose, cam, [])
    assert (u0, u1, v0, v1) == pytest.approx((280.0, 360.0, 140.0, 220.0), abs=0.2) and dist == pytest.approx(2.0, abs=0.01)
    wall = ('box', 1.0, 3.2, 1.0, 0.05, 0.0, 0.0, 1.0)
    assert FL.label_face(face, pose, cam, [wall]) is None          # hidden
    assert FL.label_face(dict(face, yaw=-math.pi / 2), pose, cam, []) is None      # seen from behind
    left = FL.label_face(dict(face, x=0.5), pose, cam, [])          # to the rover's left -> left half of the image
    assert left[2] < 320


def test_bench_environment(built):
    import finale_bench as FB
    L = built[('F1', 0)]
    env = FB.mission_env(L, dict(world='w', route='r', map='m', landmarks='l'), '/tmp/x', 'nominal', 0, None)
    assert len(env['COMP_NARROW_ZONES'].strip('[]').split(',')) == 4 * len(L.narrow)
    assert env['IGVC_DOWN_CAMERA'] == '0' and 'IGVC_ARM' not in env or os.environ.get('IGVC_ARM')
    f5 = FB.mission_env(built[('F5', 0)], dict(world='w', route='r', map='m', landmarks='l'), '/tmp/x', 'high', 3, None)
    assert f5['IGVC_ARM'] == '1' and f5['IGVC_SIM_NOISE'] == 'high'


# ------------------------------------------------------------------------------------------ the judge on synthetic drives
def _drive(L, poly, halt_before=None, speed=0.3):
    """A trace along a polyline; halt_before = (x, y, h, metres): stand 3 s with the nose that far before the point."""
    import comp_bench as CB
    pts = FM._densify(poly, 0.05)
    t, x, y, yaw, out = 0.0, [], [], [], []
    halted = False
    for k, p in enumerate(pts):
        q = pts[min(k + 1, len(pts) - 1)]
        h = math.atan2(q[1] - p[1], q[0] - p[0]) if q != p else (yaw[-1] if yaw else 0.0)
        reps = 1
        if halt_before and not halted:
            sx, sy, sh, m = halt_before
            ahead = (sx - p[0]) * math.cos(sh) + (sy - p[1]) * math.sin(sh) - CB.HL
            if 0 <= ahead <= m and math.hypot(sx - p[0], sy - p[1]) < 3.0:
                reps, halted = 60, True
        for _ in range(reps):
            x.append(p[0]); y.append(p[1]); yaw.append(h); out.append(t)
            t += 0.05 / speed
    z = np.zeros(len(x))
    return dict(t=np.array(out), x=np.array(x), y=np.array(y), yaw=np.array(yaw), roll=z, pitch=z, ex=z, ey=z, pe=z)


def _verdict(L, tr, events=(), completed=True):
    import finale_bench as FB
    rows = FB.rows_of(L, '', dict(completed=completed, duration_sim_s=1.0, final_state='COMPLETED'), tr,
                      [dict(t=str(t), source=s, text=x) for t, s, x in events], [])
    return {r[0]: r[3] for r in rows}


def _ok(v):
    bad = {k: s for k, s in v.items() if s == 'FAIL'}
    assert not bad, bad


@pytest.mark.parametrize('case', ['F1', 'F6a', 'F6b', 'F6c', 'F8'])
def test_judge_passes_a_clean_drive(built, case):
    L = built[(case, 0)]
    poly = list(L.path)
    if L.parking:                                     # end in the bay with the bay heading
        poly += [L.parking['slot']]
    _ok(_verdict(L, _drive(L, poly)))


def test_judge_traffic_stop_and_red(built):
    L = built[('F2', 0)]
    stop = L.stops[0]
    tr = _drive(L, L.path, halt_before=(stop[0], stop[1], stop[2], 1.0))
    green = [(0.0, 'signal', 'cycle start: red'), (0.1, 'signal', 'green')]
    _ok(_verdict(L, tr, green))
    assert _verdict(L, tr, [(0.0, 'signal', 'cycle start: red')])['traffic light'] == 'FAIL'
    assert _verdict(L, _drive(L, L.path), green)['STOP sign 1'] == 'FAIL'


def test_judge_decision_and_alternate(built):
    L = built[('F4qr', 0)]
    zone = L.decision['zone']
    i = min(range(len(L.path)), key=lambda k: math.dist(L.path[k], zone))
    end = (zone[0] + 7.0, zone[1])
    j = min(range(len(L.path)), key=lambda k: math.dist(L.path[k], end))
    poly = L.path[:i] + [zone] + [w[:2] for w in L.branches['LEFT']] + L.path[j:]
    log = [(1.0, 'task_state_machine_node', 'Decision zone: LEFT from QR (route=LEFT)')]
    _ok(_verdict(L, _drive(L, poly), log))
    assert _verdict(L, _drive(L, L.path), log)['decision zone'] == 'FAIL'
    L = built[('F7', 0)]
    a = L.alternates[0]
    names = [w[2] for w in L.wps]
    k, m = names.index(a['alt_for']), names.index(a['rejoin'])
    start = min(range(len(L.path)), key=lambda n: math.dist(L.path[n], L.wps[k][:2]))
    end = min(range(len(L.path)), key=lambda n: math.dist(L.path[n], L.wps[m][:2]))
    poly = L.path[:start] + [L.wps[k][:2]] + [w[:2] for w in a['waypoints']] + [L.wps[m][:2]] + L.path[end:]
    _ok(_verdict(L, _drive(L, poly)))
    v = _verdict(L, _drive(L, L.path))                 # straight through the barrier
    assert v['solid contact'] == 'FAIL' and v['alternate route'] == 'FAIL'


def test_judge_parking_off_by_30_cm(built):
    L = built[('F6a', 0)]
    s = L.parking['slot']
    poly = list(L.path)[:-5] + [(s[0], s[1] + 0.3)]
    assert _verdict(L, _drive(L, poly))['parking'] == 'FAIL'


def test_items_are_not_landmarks_and_rollback_is_complete(built):
    for (c, s), L in built.items():
        for o in L.item_solids:
            if o[0] == 'circle':
                assert not any(math.hypot(o[2] - x, o[3] - y) < 0.01 for x, y, _ in L.circles), (c, s, o[1])
        qr = sum(t['cls'] == 'qr' for t in L.targets)
        assert qr >= L.item_count.get('off_route_qr', 0)
        assert qr <= L.item_count.get('off_route_qr', 0) + (2 if L.decision else 0), (c, s)


def test_frame_pose_is_taken_at_the_image_stamp():
    import comp_hooks as CH

    class Q:
        w, x, y, z = 1.0, 0.0, 0.0, 0.0
    poses = [(1.0, (0.0, 0.0, 0.0, 0.0, Q())), (1.2, (0.2, 0.0, 0.0, 0.4, Q()))]
    p = CH.pose_at(poses, 1.1)
    assert p[0] == pytest.approx(0.1) and p[3] == pytest.approx(0.2)
    assert CH.pose_at(poses, 0.5) is None and CH.pose_at(poses, 2.0) is None


def test_run_names_do_not_collide():
    import finale_bench as FB
    base = dict(noise='nominal', layout=None, weather=None, lighting=None)
    names = {FB.run_name('F2', 0, base, v) for v in FB.variants_of('F2', 0, base)} | {FB.run_name('F2', 0, dict(base, weather='fog'), None)}
    assert len(names) == 3
