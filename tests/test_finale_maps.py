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
