"""Parking-approach speed limits, tilt-gated tape recording and the sensor-use counters (planner-polish, 2026-12-07)."""
import math
import os
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, os.path.join(ROOT, 'src', 'igvc_planning'))

from igvc_planning.approach_limits import turn_speed_cap, parking_speed_cap   # noqa: E402
from igvc_planning.tilt_gate import TiltGate, quat_roll_pitch                  # noqa: E402
from igvc_planning.sensor_use import SensorUse, arc_cut_source                 # noqa: E402


# ---- TASK A: map 5 case, v 0.6 with w -1.4 at 1.3 m from a parking goal
def test_turn_cap_binds_at_full_turn_rate():
    assert turn_speed_cap(-1.4, 0.6, 1.4) == 0.2
    assert turn_speed_cap(1.4, 0.6, 1.4) == 0.2


def test_turn_cap_is_free_below_the_knee_and_monotonic():
    assert turn_speed_cap(0.0, 0.6, 1.4) == 0.6
    assert turn_speed_cap(0.9, 0.6, 1.4) == 0.6
    caps = [turn_speed_cap(w, 0.6, 1.4) for w in (0.9, 1.0, 1.1, 1.2, 1.3, 1.4)]
    assert all(a >= b for a, b in zip(caps, caps[1:]))
    assert abs(turn_speed_cap(1.15, 0.6, 1.4) - 0.4) < 1e-9


def test_turn_cap_off_and_never_above_max_v():
    assert turn_speed_cap(1.4, 0.6, 1.4, w_free=0.0) == 0.6
    assert turn_speed_cap(1.4, 0.15, 1.4, v_turn=0.2) == 0.15


def test_parking_cap_only_for_a_heading_goal_inside_the_radius():
    assert parking_speed_cap(1.3, True, 2.5, 0.3) == 0.3
    assert parking_speed_cap(3.0, True, 2.5, 0.3) == math.inf
    assert parking_speed_cap(1.3, False, 2.5, 0.3) == math.inf
    assert parking_speed_cap(1.3, True, 2.5, 0.0) == math.inf


def test_map5_swing_arc_is_gone_from_the_candidates():
    """The arc the planner chose on map 5 (v 0.6, w -1.4) exceeds both caps; a legal replacement keeps a small radius."""
    cap = min(turn_speed_cap(-1.4, 0.6, 1.4), parking_speed_cap(1.3, True, 2.5, 0.3))
    assert 0.6 > cap
    assert cap / 1.4 < 0.2                      # radius of the best remaining arc: 0.14 m, turns nearly on the spot


# ---- TASK B: tilt gate
def test_tilt_gate_blocks_on_pitch_roll_and_settles():
    g = TiltGate(0.05, 0.15, 0.8)
    assert not g.update(1.0, 0.0, 0.0)
    assert not g.tilt_at(1.0)
    assert g.update(2.0, 0.0, 0.10)               # ramp: pitch 0.10 rad
    assert g.tilt_at(2.0)
    assert not g.update(2.5, 0.0, 0.0)
    assert g.tilt_at(2.5)                         # inside the settle time
    assert g.tilt_at(2.8)
    assert not g.tilt_at(2.9)                     # settled: 2.0 + 0.8 passed
    g2 = TiltGate(0.05, 0.15, 0.8)
    assert g2.update(1.0, 0.08, 0.0)              # roll alone
    assert g2.tilt_at(1.0)


def test_tilt_gate_pitch_rate_and_base_flag():
    g = TiltGate(0.05, 0.15, 0.5)
    tripped = False
    for k in range(1, 12):                         # pitch rises 0.4 rad/s at 100 Hz, stays under the 0.05 rad angle limit (max 0.044)
        tripped = g.update(k * 0.01, 0.0, 0.4 * k * 0.01) or tripped
    assert tripped and g.pitch_rate > 0.15
    g3 = TiltGate(0.05, 0.15, 0.5)
    assert g3.update(5.0, 0.0, 0.0, base_tilted=True)
    assert g3.tilt_at(5.4) and not g3.tilt_at(5.6)


def test_tilt_gate_quiet_rover_is_not_blocked():
    g = TiltGate(0.05, 0.15, 0.8)
    for k in range(200):
        t = k * 0.01
        g.update(t, 0.004 * math.sin(40 * t), 0.004 * math.cos(37 * t))
    assert not g.tilt_at(1.5)


def test_quat_roll_pitch():
    s = math.sin(0.1)
    roll, pitch = quat_roll_pitch(0.0, math.sin(0.05), 0.0, math.cos(0.05))     # 0.1 rad about y
    assert abs(pitch - 0.1) < 1e-9 and abs(roll) < 1e-9
    roll, pitch = quat_roll_pitch(math.sin(0.05), 0.0, 0.0, math.cos(0.05))
    assert abs(roll - 0.1) < 1e-9 and abs(pitch) < 1e-9
    assert s > 0


# ---- TASK C: counters
def test_arc_cut_source_us_counts_only_when_lidar_leaves_the_arc_open():
    assert arc_cut_source(0.5, 0.05, 9.0, 0.1, 0.1) == {'us'}
    assert arc_cut_source(0.05, 0.05, 9.0, 0.1, 0.1) == {'lidar'}          # lidar cut it anyway: not an ultrasonic veto
    assert arc_cut_source(0.5, 9.0, 0.02, 0.1, 0.1) == {'tape'}
    assert arc_cut_source(0.5, 9.0, 9.0, 0.1, 0.1) == set()


def test_sensor_use_summary_counts_and_formats():
    s = SensorUse()
    for k in range(10):
        s.commit_cycle({'lidar'} if k < 4 else {'us', 'tape'} if k == 9 else set(), changed=(k == 9))
        s.narrow('measured' if k % 2 else 'map')
        if k < 5:
            s.add('lane_cue')
    s.add('tape_frames', 3)
    s.add('tape_skipped_tilt', 2)
    assert s.c['cycles'] == 10 and s.c['lidar_veto'] == 4 and s.c['us_veto'] == 1 and s.c['tape_veto'] == 1 and s.c['us_changed'] == 1
    assert s.c['narrow_measured'] == 5 and s.c['narrow_map'] == 5 and s.c['narrow_held'] == 0
    line = s.summary()
    assert line.startswith('sensor use: ') and 'us_changed_arc=1' in line and 'lane_cue=5 (50% of cycles)' in line
    assert 'tape_frames=3' in line and 'tape_skipped_tilt=2' in line
