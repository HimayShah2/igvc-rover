"""Grasp gates (pure functions): size, stability, expected location. No ROS spin."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_perception'))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_planning'))
from igvc_perception.camera_node import blob_size_m, size_gate, StabilityTracker
from igvc_planning.task_state_machine_node import grasp_location_ok

FX = 350.5
W, H, TOL = 0.07, 0.12, 0.30
BASE_Z, ARM_Z = 0.33, 0.35
STATION = (34.0, 0.0)
GOOD_Z = BASE_Z + 0.5 * H - ARM_Z          # expected centre z in the arm frame


def size_ok(w_px, h_px, depth, opening=0.0):
    w_m, h_m = blob_size_m(w_px, h_px, depth, FX)
    return size_gate(w_m, h_m, W, H, TOL, opening)


def px_for(size_m, depth):
    return size_m * FX / depth


def test_wrong_sized_red_blob_rejected():
    # a 15 cm x 30 cm red object at 1.0 m
    ok, why = size_ok(px_for(0.15, 1.0), px_for(0.30, 1.0), 1.0)
    assert not ok and 'width' in why


def test_right_sized_green_blob_at_right_place_accepted():
    # colour is not part of the gates: a green 7 x 12 cm object at the station, centre at the pedestal height
    ok, why = size_ok(px_for(0.07, 1.0), px_for(0.12, 1.0), 1.0)
    assert ok, why
    ok, why = grasp_location_ok((33.2, 0.3), STATION, 2.0, GOOD_Z, BASE_Z, H, ARM_Z, 0.08)
    assert ok, why


def test_right_sized_blob_at_wrong_height_rejected():
    ok, why = grasp_location_ok((33.2, 0.0), STATION, 2.0, GOOD_Z - 0.30, BASE_Z, H, ARM_Z, 0.08)
    assert not ok and 'z' in why


def test_right_sized_blob_far_from_station_rejected():
    ok, why = grasp_location_ok((20.0, 0.0), STATION, 2.0, GOOD_Z, BASE_Z, H, ARM_Z, 0.08)
    assert not ok and 'station' in why


def test_unstable_blob_rejected():
    t = StabilityTracker(5, 0.05)
    res = [t.update((0.3 + 0.10 * i, 0.0, GOOD_Z)) for i in range(8)]     # jumps 10 cm per frame
    assert not any(res)


def test_stable_blob_accepted_after_five_frames():
    t = StabilityTracker(5, 0.05)
    res = [t.update((0.30 + 0.002 * i, 0.01, GOOD_Z)) for i in range(5)]
    assert res == [False, False, False, False, True]
    assert t.update(None) is False and t.count == 0                          # a lost frame resets the count


def test_gripper_opening_gate():
    w_px, h_px = px_for(0.07, 1.0), px_for(0.12, 1.0)
    assert size_ok(w_px, h_px, 1.0, opening=0.0)[0]                          # not set: skipped
    assert size_ok(w_px, h_px, 1.0, opening=0.10)[0]
    ok, why = size_ok(w_px, h_px, 1.0, opening=0.05)
    assert not ok and 'opening' in why


def test_sim_test_opening_0_05():
    # 0.05 m is a simulation test value, not the real gripper. size_gate(w, h, want_w, want_h, tol, opening)
    assert size_gate(0.050, 0.12, 0.07, 0.12, 0.30, 0.05)[0]                 # within the opening and within +-30 %
    ok, why = size_gate(0.064, 0.12, 0.07, 0.12, 0.30, 0.05)                 # measured 7 cm payload width in sim
    assert not ok and 'opening' in why
    ok, why = size_gate(0.105, 0.12, 0.07, 0.12, 0.30, 0.05)                 # "starts close" blob
    assert not ok


def test_small_items_with_0_05_opening():
    # small items (expected size set to the item) through the pixel path at several ranges
    for size in (0.025, 0.035, 0.045):
        for depth in (0.3, 0.6, 1.0):
            w_m, h_m = blob_size_m(px_for(size, depth), px_for(0.12, depth), depth, FX)
            ok, why = size_gate(w_m, h_m, size, 0.12, TOL, 0.05)
            assert ok, (size, depth, why)
    w_m, h_m = blob_size_m(px_for(0.06, 0.6), px_for(0.12, 0.6), 0.6, FX)
    ok, why = size_gate(w_m, h_m, 0.06, 0.12, TOL, 0.05)                    # 6 cm item > 5 cm opening
    assert not ok and 'opening' in why


def test_one_row_range_jitter_is_tolerated_but_a_jump_is_not():
    t = StabilityTracker(5, 0.05)
    res = [t.update((0.30 + (0.04 if i % 2 else 0.0), 0.0, GOOD_Z), slack_m=0.03) for i in range(5)]
    assert res[-1]
    t = StabilityTracker(5, 0.05)
    assert not any(t.update((0.30 + 0.15 * i, 0.0, GOOD_Z), slack_m=0.03) for i in range(8))


def test_size_gate_range_accepts_the_station_objects():
    from igvc_perception.camera_node import size_gate_range
    wr, hr = (0.045, 0.10), (0.05, 0.16)
    assert size_gate_range(0.070, 0.12, wr, hr)[0]          # the 7 x 12 cm payload cylinder
    assert size_gate_range(0.086, 0.105, wr, hr)[0]         # 6 x 6 x 10 cm box seen corner-on (measured in S4b, 3 objects)
    assert size_gate_range(0.076, 0.067, wr, hr)[0]         # 7 cm wide, 6 cm high cylinder (rejected by the old +-30 % gate)
    ok, why = size_gate_range(0.15, 0.12, wr, hr)           # a barrel
    assert not ok and 'width' in why
    ok, why = size_gate_range(0.07, 0.30, wr, hr)           # a cone
    assert not ok and 'height' in why
    ok, why = size_gate_range(0.09, 0.12, wr, hr, opening_m=0.05)
    assert not ok and 'opening' in why


def _speed_node():
    from igvc_perception.camera_node import CameraPerceptionNode
    return object.__new__(CameraPerceptionNode)


def test_speed_limit_digits_from_clean_textures_at_range_and_squeeze():
    import cv2
    import os
    tex = os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_simulation', 'textures')
    node = _speed_node()
    for nm in ('20', '30', '50'):
        g0 = cv2.cvtColor(cv2.imread(os.path.join(tex, f'sign_speed_{nm}.png')), cv2.COLOR_BGR2GRAY)
        for size in (120, 64, 52):                  # 52 px = about 2.4 m, inside the 2.5 m action range
            for squeeze in (1.0, 0.87, 0.7):        # 0.87 = 30 deg off the sign normal
                w = max(8, int(size * squeeze))
                g = cv2.resize(cv2.GaussianBlur(g0, (0, 0), max(0.1, g0.shape[0] / size / 2.5)), (w, size), interpolation=cv2.INTER_AREA)
                if min(g.shape) < 48:
                    assert node._classify_speed_limit(g) == 'SPEED_LIMIT'
                else:
                    assert node._classify_speed_limit(g) == f'SPEED_LIMIT_{nm}', (nm, size, squeeze)


def test_speed_limit_small_blob_is_generic_not_a_wrong_number():
    import cv2
    import os
    tex = os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_simulation', 'textures')
    g0 = cv2.cvtColor(cv2.imread(os.path.join(tex, 'sign_speed_20.png')), cv2.COLOR_BGR2GRAY)
    for size, squeeze in ((40, 0.87), (28, 0.87), (22, 1.0)):    # the clean 20 read as 30 / 50 / nothing at these sizes
        g = cv2.resize(cv2.GaussianBlur(g0, (0, 0), g0.shape[0] / size / 2.5), (int(size * squeeze), size), interpolation=cv2.INTER_AREA)
        assert _speed_node()._classify_speed_limit(g) == 'SPEED_LIMIT'
