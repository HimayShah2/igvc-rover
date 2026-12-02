"""Stall guard (pure logic of pose_estimator_node.StallGuard). No ROS spin."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_localization'))
from igvc_localization.pose_estimator_node import StallGuard

DT = 0.02


def run(guard, secs, v_enc=0.3, gyro=0.0, t0=0.0, **kw):
    t, out = t0, []
    fresh = kw.pop('vo_fresh', None)        # (speed, quality): a camera sample stamped with the current time at every step
    while t < t0 + secs:
        k = dict(kw, vo_v=fresh[0], vo_q=fresh[1], vo_t=t) if fresh else kw
        out.append(guard.update(t, v_enc, gyro, **k))
        t += DT
    return out, t


def vo(v, now=None, q=0.9):
    return dict(vo_fresh=(v, q))


def test_no_evidence_unchanged():
    out, _ = run(StallGuard(), 5.0)
    assert set(out) == {1.0}


def test_vo_zero_confirms_after_debounce_and_scales():
    g = StallGuard(scale=0.1)
    out, t = run(g, 0.4, **vo(0.0, 0.0))        # shorter than confirm_s
    assert set(out) == {1.0}
    out, t = run(g, 1.0, t0=t, **vo(0.0, t))
    assert out[-1] == 0.1 and g.stalled


def test_release_when_camera_sees_motion():
    g = StallGuard()
    _, t = run(g, 2.0, **vo(0.0, 0.0))
    assert g.stalled
    out, _ = run(g, 1.0, t0=t, **vo(0.3, t))
    assert out[-1] == 1.0 and not g.stalled


def test_normal_driving_with_matching_camera_is_not_stalled():
    out, _ = run(StallGuard(), 5.0, **vo(0.29, 0.0))
    assert set(out) == {1.0}


def test_slow_encoder_speed_never_stalls():
    out, _ = run(StallGuard(), 3.0, v_enc=0.05, **vo(0.0, 0.0))
    assert set(out) == {1.0}


def test_turning_body_vetoes():
    out, _ = run(StallGuard(), 3.0, gyro=0.8, **vo(0.0, 0.0))
    assert set(out) == {1.0}


def test_stale_or_low_quality_camera_ignored():
    g = StallGuard()
    out, _ = run(g, 3.0, vo_v=0.0, vo_q=0.1, vo_t=0.0)
    assert set(out) == {1.0}
    out, _ = run(g, 1.0, t0=100.0, vo_v=0.0, vo_q=0.9, vo_t=0.0)     # sample 100 s old
    assert set(out) == {1.0}


def test_slip_traction_loss_needs_full_stall_ratio():
    g = StallGuard()
    out, _ = run(g, 3.0, slip_ratio=0.4, slip_loss=True, slip_t=0.0)  # partial slip: moving
    assert set(out) == {1.0}
    g = StallGuard()
    _, t = run(g, 2.0, slip_ratio=0.8, slip_loss=True, slip_t=0.0)
    assert g.stalled is False                                          # slip sample is stale after 0.5 s
    g = StallGuard()
    t = 0.0
    for _ in range(100):
        g.update(t, 0.3, 0.0, slip_ratio=0.8, slip_loss=True, slip_t=t)
        t += DT
    assert g.stalled


def test_disabled_is_identity():
    out, _ = run(StallGuard(enable=False), 3.0, **vo(0.0, 0.0))
    assert set(out) == {1.0}


def test_node_defaults_catch_a_blocked_creep_and_hold_the_pose():
    """S4b 2026-12-02: a rover creeping at 0.06 m/s against the pedestal spins its wheels; with the node defaults the guard confirms in 0.3 s and holds."""
    from igvc_localization.pose_estimator_node import STALL_DEFAULTS
    g = StallGuard(**STALL_DEFAULTS)
    out, _ = run(g, 1.0, v_enc=0.06, **vo(0.0, 0.0))
    assert out[-1] == 0.0 and g.stalled
    first = next(i for i, s in enumerate(out) if s == 0.0)
    assert first * DT <= 0.4                                  # confirmed within about 0.3 s


def test_node_defaults_do_not_stall_a_real_creep_or_a_creep_below_v_min():
    from igvc_localization.pose_estimator_node import STALL_DEFAULTS
    g = StallGuard(**STALL_DEFAULTS)
    out, _ = run(g, 3.0, v_enc=0.06, **vo(0.06, 0.0))         # the flow sees the creep too: not a stall
    assert set(out) == {1.0}
    out, _ = run(StallGuard(**STALL_DEFAULTS), 3.0, v_enc=0.03, **vo(0.0, 0.0))
    assert set(out) == {1.0}                                  # below v_min nothing can be a stall


def test_body_sliding_back_while_wheels_turn_forward_is_a_stall():
    g = StallGuard(v_min=0.04, confirm_s=0.3, scale=0.0)
    out, _ = run(g, 1.0, v_enc=0.2, **vo(-0.12))
    assert out[-1] == 0.0
    g = StallGuard(v_min=0.04, confirm_s=0.3, scale=0.0)
    out, _ = run(g, 1.0, v_enc=-0.2, **vo(0.12))     # reversing wheels, body pushed forward
    assert out[-1] == 0.0
    g = StallGuard(v_min=0.04, confirm_s=0.3, scale=0.0)
    out, _ = run(g, 1.0, v_enc=-0.2, **vo(-0.19))    # normal reversing
    assert set(out) == {1.0}
