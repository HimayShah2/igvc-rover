"""Mega arm ramp, waypoint queue and estimate (firmware/mega_controller/include/arm_ramp.h) against its Python mirror
(src/igvc_simulation/igvc_simulation/arm_ramp.py, used by simulated_mega_bridge).

The REAL C++ header is compiled on the host (test/host_protocol.cpp 'arm' mode) and driven with the same scripts as the mirror:
every step must give the same integer state. Plus the ramp math itself: rate, uneven dt, freeze, queue, gripper back-off, elbow pulse.
What this does NOT prove: that the RKI-1248 servos follow the ramp (loaded speed: owner measurement), servo timing, the ADC.
"""
import math
import os
import random
import shutil
import struct
import subprocess
import sys

import pytest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, os.path.join(ROOT, 'src', 'igvc_simulation'))
from igvc_simulation.arm_ramp import Ramp, defaults_from_geometry, G_HELD, G_OPEN, G_DWELL, G_CLOSING  # noqa: E402

SRC = os.path.join(ROOT, 'firmware', 'mega_controller', 'test', 'host_protocol.cpp')
try:
    import yaml
    with open(os.path.join(ROOT, 'src', 'igvc_description', 'config', 'robot_geometry.yaml')) as f:
        GEO = yaml.safe_load(f)['robot_geometry']
except Exception:                         # pragma: no cover
    GEO = {}


def geo(name, default, logger=None):
    return GEO.get(name, default)


def mirror():
    return Ramp(**defaults_from_geometry(geo))


def f32hex(x):
    return '%08x' % struct.unpack('<I', struct.pack('<f', x))[0]


@pytest.fixture(scope='module')
def host(tmp_path_factory):
    if shutil.which('g++') is None:
        pytest.skip('needs g++')
    exe = str(tmp_path_factory.mktemp('arm') / 'host_protocol')
    subprocess.run(['g++', '-std=c++11', '-Wall', '-Werror', '-O1', SRC, '-o', exe], check=True)
    return exe


def run_both(host, script):
    """script: list of ('cmd', q, close) / ('step', dt, ca) / ('freeze', f) / ('config', bytes). Returns (c_lines, py_lines)."""
    lines, py, r = [], [], mirror()
    for op in script:
        if op[0] == 'cmd':
            lines.append('cmd ' + ' '.join(f32hex(v) for v in op[1]) + f' {int(op[2])}')
            r.command(op[1], op[2])
        elif op[0] == 'step':
            lines.append(f'step {op[1]} {op[2]}')
            r.step(op[1], op[2])
            py.append(r.state_line())
        elif op[0] == 'freeze':
            lines.append(f'freeze {int(op[1])}')
            r.set_frozen(op[1])
        elif op[0] == 'config':
            lines.append('config ' + op[1].hex())
            py.append(f'cfg {1 if r.configure(op[1]) else 0}')
    out = subprocess.run([host, 'arm'], input='\n'.join(lines) + '\n', capture_output=True, text=True, check=True).stdout.splitlines()
    return out, py


STOW = [0.0, math.radians(75), math.radians(-110), -1.0472]
REACH = [0.0, 0.49, -0.74, -1.0472]
HOLD = [1.466, 1.116, -1.613, -1.0472]


def test_mirror_matches_firmware_on_a_pick_sequence(host):
    s = []
    for q, close in ((STOW, True), (STOW, False), (REACH, False), (REACH, True), (HOLD, True), (HOLD, False), (STOW, True)):
        s.append(('cmd', q, close))
        for _ in range(40):
            s.append(('step', 20, -1))
    c, py = run_both(host, s)
    assert c == py


def test_mirror_matches_firmware_on_random_scripts(host):
    rng = random.Random(3)
    for trial in range(15):
        s = []
        for _ in range(120):
            k = rng.random()
            if k < 0.12:
                s.append(('cmd', [rng.uniform(-2.5, 2.5) for _ in range(4)], rng.random() < 0.5))
            elif k < 0.15:
                s.append(('freeze', rng.random() < 0.5))
            elif k < 0.17:
                s.append(('config', struct.pack('<4HHBBB', *[rng.randrange(0, 7000) for _ in range(4)], rng.randrange(0, 12000),
                                                rng.randrange(256), rng.randrange(40), rng.randrange(60))))
            else:
                s.append(('step', rng.choice([1, 7, 20, 20, 20, 33, 35, 150]), rng.choice([-1, -1, 0, 5, 12, 30])))
        c, py = run_both(host, s)
        assert c == py, f'trial {trial}'


def test_ramp_rate_is_exact_with_an_uneven_loop():
    """The ultrasonic pulseIn() stretches some passes to 35 ms: the carried remainder keeps the average rate (1.0 rad/s shoulder)."""
    r = mirror()
    r.command([0.0, 1.3090 - 0.5, -1.9199, -1.0472], True)   # shoulder 0.5 rad down, others at the stow values
    t, dts = 0, [20, 35, 20, 21, 33, 20]
    i = 0
    while r.moving():
        dt = dts[i % len(dts)]
        r.step(dt, -1)
        t += dt
        i += 1
        assert t < 2000
    assert abs(t - 500) <= 35        # 0.5 rad at 1.0 rad/s = 0.5 s, within one pass


def test_estimate_is_the_ramp_not_the_command():
    r = mirror()
    r.command(REACH, True)
    r.step(20, -1)
    j = r.joints_rad()
    assert abs(j[1] - STOW[1]) < 0.03 and abs(j[1] - REACH[1]) > 0.5     # moved 0.02 rad in 20 ms, nowhere near the command


def test_repeat_is_ignored_and_poses_queue():
    r = mirror()
    for _ in range(10):
        r.command(REACH, False)                 # the Pi streams the same pose: one waypoint
    assert len(r.pending) == 0 and r.moving()
    r.command(HOLD, False)
    r.command(STOW, True)
    assert len(r.pending) == 2
    seq = r.wp_seq
    for _ in range(1000):
        r.step(20, -1)
    assert r.wp_seq == seq + 3 and not r.moving() and r.pos == [int(round(v * 1e4)) for v in STOW[:3]] + [-10472]


def test_freeze_holds_the_estimate_and_keeps_the_gripper():
    r = mirror()
    r.command(REACH, True)
    for _ in range(10):
        r.step(20, -1)
    held = list(r.pos)
    r.set_frozen(True)
    for _ in range(50):
        r.step(20, -1)
    assert r.pos == held and r.active[1] == 1
    assert not r.command(STOW, False)            # ignored while frozen
    r.set_frozen(False)
    assert r.command(REACH, True)                 # the first pose after the freeze is accepted even if it equals the old one


def test_gripper_ramps_then_backs_off_without_sensor():
    r = mirror()
    r.command(STOW, False)
    for _ in range(100):
        r.step(20, -1)
    assert r.grip_phase == G_OPEN and r.grip_us == r.open_us
    r.command(REACH, True)
    r.step(20, -1)
    assert r.grip_phase == G_CLOSING and r.grip_us == r.open_us + 24          # 1200 us/s: no jump to closed
    while r.grip_phase == G_CLOSING:
        r.step(20, -1)
    assert r.grip_phase == G_DWELL and r.grip_us == r.close_us
    while r.grip_phase == G_DWELL:
        r.step(20, -1)
    assert r.grip_phase == G_HELD and r.grip_us == r.close_us - r.backoff and not r.grip_contact


def test_gripper_stops_on_a_current_stall_and_backs_off():
    r = mirror()
    r.command(STOW, False)
    for _ in range(100):
        r.step(20, 0)
    r.command(REACH, True)
    for _ in range(20):
        r.step(20, 2)                           # closing on air: low current
    us_contact = r.grip_us
    for _ in range(14):
        r.step(20, 30)                          # 1.5 A: the fingers met the object
    assert r.grip_phase == G_CLOSING
    r.step(20, 30)                              # 15 x 20 ms = the 300 ms dwell
    assert r.grip_contact and r.grip_phase == G_HELD and r.grip_us < r.close_us - r.backoff
    assert r.grip_us <= us_contact + 15 * 24 - r.backoff


def test_config_refuses_out_of_range():
    r = mirror()
    assert not r.configure(struct.pack('<4HHBBB', 10, 1000, 1000, 1000, 1200, 60, 12, 30))
    assert r.configure(struct.pack('<4HHBBB', 500, 500, 500, 500, 600, 40, 10, 20)) and r.rates == [500] * 4


def test_elbow_pulse_spans_the_real_servo(host):
    """Elbow limits -2.09 / 0.52 rad map inside 500..2500 us at 636.6 us/rad (the old map scaled 229 deg onto 180 deg)."""
    out = subprocess.run([host, 'arm'], input='pulse -20900 2\npulse 5200 2\npulse 0 2\npulse 10000 0\n', capture_output=True,
                         text=True, check=True).stdout.split()
    lo, hi, zero, w = (int(v) for v in out)
    assert (hi - lo) == pytest.approx((0.52 + 2.09) * 636.6, abs=1)
    assert 500 <= lo < hi <= 2500 and zero == 2000 and w == 1500 + 637
