"""flow_calib.py pure helpers: integration of /vo_speed samples and the scale value (no ROS, no Gazebo)."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'tools', 'validation', 'robust'))
import flow_calib  # noqa: E402


def samples(v, hz=50.0, secs=10.0, q=0.8, scale=1.0):
    n = int(hz * secs)
    return [(i / hz, v * scale, q) for i in range(n + 1)]


def test_integral_and_scale():
    s = samples(0.3, scale=1.03)
    d = flow_calib.integrate_flow(s, 0.0, 10.0)
    assert abs(d - 3.0 * 1.03) < 0.02
    assert abs(flow_calib.scale_from(d, 3.0) - 1.03) < 0.01


def test_low_quality_samples_are_not_counted_and_reduce_coverage():
    s = [(t, v, 0.0 if 4.0 <= t < 6.0 else q) for t, v, q in samples(0.3)]
    assert abs(flow_calib.integrate_flow(s, 0.0, 10.0) - 0.3 * 8.1) < 0.03     # the 2 s gap is not invented, only 0.1 s is held
    assert abs(flow_calib.coverage(s, 0.0, 10.0) - 0.8) < 0.02


def test_a_long_gap_is_held_at_most_max_hold():
    s = [(0.0, 0.5, 0.8), (5.0, 0.5, 0.8)]
    assert abs(flow_calib.integrate_flow(s, 0.0, 5.0) - 0.5 * 0.1) < 1e-9


def test_zero_true_distance_is_rejected():
    try:
        flow_calib.scale_from(1.0, 0.0)
    except ValueError:
        return
    raise AssertionError('no ValueError')


def test_isolated_dropouts_are_bridged():
    s = [(t, v, 0.0 if i % 50 == 7 else q) for i, (t, v, q) in enumerate(samples(0.3))]      # one dropped sample per second
    assert abs(flow_calib.integrate_flow(s, 0.0, 10.0) - 3.0) < 0.03
