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
    end = L.decision['rejoin']
    j = min(range(len(L.path)), key=lambda k: math.dist(L.path[k], end))
    poly = L.path[:i] + [zone] + [w[:2] for w in L.branches['LEFT']] + L.path[j:]
    log = [(1.0, 'task_state_machine_node', 'Decision zone: LEFT from QR (route=LEFT)')]
    _ok(_verdict(L, _drive(L, poly), log))
    assert _verdict(L, _drive(L, L.path), log)['decision zone'] == 'FAIL'
    L = built[('F7', 0)]
    a = L.alternates[0]
    names = [w[2] for w in L.wps]
    k, m = names.index(a['alt_for']) - 1, names.index(a['rejoin'])          # the alternate drops alt_for and starts before it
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


# ------------------------------------------------------------------------------------------ the street network
def _near(a, p):
    return float(np.hypot(a[:, 0] - p[0], a[:, 1] - p[1]).min())


def test_route_stays_on_the_drivable_network(built):
    """Both sides of the rover (+-half footprint width) lie on a street, a paved area (lay-by, bay) or a junction corner."""
    for key, L in built.items():
        roads, junctions = L.net.samples(), L.net.junctions()
        for line in [L.path] + list(L.side_legs):
            for i in range(1, len(line) - 1, 3):
                (ax, ay), (x, y), (bx, by) = line[i - 1], line[i], line[i + 1]
                n = math.hypot(bx - ax, by - ay) or 1.0
                for s in (-FM.FOOT_W / 2, FM.FOOT_W / 2):
                    q = (x - (by - ay) / n * s, y + (bx - ax) / n * s)
                    on_road = _near(roads, q) <= L.hw + 0.05
                    paved = any(r[0] - 0.05 <= q[0] <= r[2] + 0.05 and r[1] - 0.05 <= q[1] <= r[3] + 0.05 for r in L.patches)
                    corner = any(math.dist(q, c) < 1.6 * L.hw for c in junctions)
                    assert on_road or paved or corner, (key, L.family, round(q[0], 2), round(q[1], 2))


@pytest.mark.parametrize('family', (None,) + FM.FAMILIES)
def test_no_cross_street_ends_in_a_stub(family):
    """The owner's fault: a street that leaves a junction and stops after a metre or two."""
    for case in FM.cases():
        L = FM.build(case, 0, family=family)
        h = FM.FN.Hash(L.net.roads)
        for k, end, p, _ in L.net._open_ends():
            assert L.net._run(h, k, end) >= 4.0, (case, family, tuple(np.round(p, 1)))


def test_parking_bay_furniture_is_off_the_streets(built):
    for key, L in built.items():
        if not L.parking:
            continue
        roads = L.net.samples()
        for o in L.statics:
            if o[1].startswith('slot_side'):
                assert _near(roads, o[2:4]) >= L.hw + 0.1, (key, o[1])


@pytest.mark.parametrize('family', FM.FAMILIES)
def test_network_is_connected_and_every_end_is_closed(family):
    for case in ('F1', 'F2', 'F4qr'):
        L = FM.build(case, 0, family=family)
        roads = L.net.roads
        h = FM.FN.Hash(roads)
        group = list(range(len(roads)))

        def root(i):
            while group[i] != i:
                i = group[i]
            return i
        for k, r in enumerate(roads):
            for p in r.a:
                rows, _ = h.near(p, 0.5)
                for other in set(rows[:, 4].astype(int)):
                    group[root(other)] = root(k)
            for x, y, rr in L.net.discs:                       # streets meet on a roundabout
                if min(abs(_near(r.a, (x, y)) - rr), 1.0) < 0.5:
                    circle = next(i for i, c in enumerate(roads) if c.kind == 'circle')
                    group[root(k)] = root(circle)
        assert len({root(i) for i in range(len(roads))}) == 1, (case, family)
        barriers = [o for o in L.statics if o[1].startswith('dead_end_barrier')]
        assert len(barriers) == len(L.net.dead_ends()), (case, family)
        assert len(L.net.junctions()) >= 4, (case, family)


def _assert_lines_continuous(L, key):
    """Along every street each of the three lines has paint every metre, except where the line lies in another street's surface."""
    h = FM.FN.Hash(L.net.roads)
    for k, (got, road) in enumerate(zip(L.lines, L.net.roads)):
        for name in ('left', 'centre', 'right'):
            pts, keep = got[name]
            run = 0.0
            for i in range(len(pts)):
                missing = not keep[i] and not got['dup'][i] and not got['box'][i]
                if missing:                                   # junction box: within another street's half width
                    rows, _ = h.near(pts[i], L.hw + 0.1)
                    missing = not (rows[:, 4] != k).any()
                run = run + FM.FN.STEP if missing else 0.0
                assert run <= 1.0, (key, road.kind, name, tuple(np.round(road.a[i], 2)))


def test_lane_lines_are_continuous(built):
    for key, L in built.items():
        if key[1] == 0:
            _assert_lines_continuous(L, key)


@pytest.mark.parametrize('family', FM.FAMILIES)
def test_lane_lines_are_continuous_in_every_family(family):
    for case in ('F1', 'F4qr'):
        _assert_lines_continuous(FM.build(case, 0, family=family), (case, family))


def test_zebras_lie_across_streets_at_junctions(built):
    for key, L in built.items():
        junctions = L.net.junctions() + [(x, y) for x, y, _ in L.net.discs]
        roads = L.net.samples()
        for p, _ in L.zebras:
            if L.item_count.get('pedestrian_crossing'):
                continue
            assert _near(roads, p) < 0.3, (key, p)
            assert min(math.dist(p, j) for j in junctions) < 2 * L.hw + 4.0, (key, p)


def test_kerb_height_and_building_size(built):
    assert 0.08 <= FM.KERB_H <= 0.12
    seen_kerbs = 0
    for key, L in built.items():
        text = L.world_text()
        if L.kerbs:
            block = text[text.index('name="road_kerbs"'):].split('</model>')[0]
            heights = {float(m.group(1)) for m in re.finditer(r'<size>[\d.]+ [\d.]+ ([\d.]+)</size>', block)}
            assert heights and all(0.08 <= h <= 0.12 for h in heights), (key, heights)
            seen_kerbs += 1
        for m in re.finditer(r'<model name="building_\d+">.*?<size>([\d.]+) ([\d.]+) ([\d.]+)</size>', text):
            sx, sy, h = (float(v) for v in m.groups())
            assert min(sx, sy) >= 3.0 and max(sx, sy) <= 8.0 and 2.0 <= h <= 6.0, (key, sx, sy, h)
    assert seen_kerbs > 10
    assert all(L.buildings >= 3 for (c, s), L in built.items() if FM.STYLE[L.family][0] == 'buildings')


@pytest.mark.parametrize('family', FM.FAMILIES)
def test_corridor_check_passes_on_seeds_1_to_8(family):
    """build() raises on a solid in the corridor or a missing legal gap. Every family x seed, the case rotating through all of them
    (the full case x family x seed product is over 1000 builds)."""
    cases = FM.cases()
    for seed in range(1, 9):
        case = cases[(FM.FAMILIES.index(family) * 8 + seed) % len(cases)]
        L = FM.build(case, seed, family=family)
        assert FM.corridor_problems(L) == [] and L.reachable() is None, (case, seed, family)


def test_corridor_check_rejects_a_box_in_the_lane_and_a_low_bar():
    L = FM.build('F2', 0)
    assert FM.corridor_problems(L) == []
    x, y = L.path[len(L.path) // 2]
    L.box('stray', x, y, 0.0, 0.2, 0.2, 0.5, '1 0 0')
    assert any('stray' in t for t in FM.corridor_problems(L))
    L = FM.build('F2', 0)
    L.box('low_bar', x, y, 0.5, 0.05, 2.0, 0.2, '1 0 0', solid=False)
    assert any('overhang' in t for t in FM.corridor_problems(L))
    with pytest.raises(RuntimeError):
        L.finalize()


def test_warehouse_seed_21_has_nothing_low_in_the_aisle():
    """The owner's fault: an overhang bar and poles in the travel aisle (F1 seed 21)."""
    L = FM.build('F1', 21)
    assert FM.corridor_problems(L) == []


def test_renderer_draws_a_world(built, tmp_path):
    import render_topdown as R
    w = tmp_path / 'w.sdf'
    w.write_text(built[('F4qr', 0)].world_text())
    assert set(R.routes(str(w))) >= {'main', 'side 0', 'side 1'}
    R.render(str(w), str(tmp_path / 'w.png'), 400)
    assert (tmp_path / 'w.png').stat().st_size > 5000
