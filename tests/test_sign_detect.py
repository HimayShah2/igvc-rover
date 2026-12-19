"""Shape-first sign / lamp detector (igvc_perception/sign_detect.py): real sim frames (tests/data/signs), the generated bank
(tests/sign_bank.py, TEST split seeds >= 1000), per-sign consensus, camera_node wiring and the CPU time per frame."""
import os
import sys
import time

import cv2
import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'src', 'igvc_perception'))
import sign_bank as B                                  # noqa: E402
from igvc_perception import sign_detect as sd          # noqa: E402

CFG = sd.SignConfig()


def frame(name):
    return cv2.imread(os.path.join(HERE, 'data', 'signs', name + '.jpg'))


def detect(img, cfg=CFG):
    d, r = sd.detect_signs_and_lights(img, cfg, B.FX, B.PITCH, B.CAMZ, B.RED_CUT, B.LIGHT_CUT)
    return d


def tags(d):
    return sorted(x.tag for x in d)


# ---------------------------------------------------------------- real sim frames
@pytest.mark.parametrize('name', ['stop_a_0.9', 'stop_a_1.5', 'stop_a_2.5', 'stop_a_4.0'])
def test_stop_sign_real_frames(name):
    d = detect(frame(name))
    assert tags(d) == ['STOP_SIGN']          # dark sim render (V ~52): the old V>=60 mask saw no red at all


@pytest.mark.parametrize('name,tag', [('lamp_red_2.0', 'TRAFFIC_LIGHT_RED'), ('lamp_red_4.0', 'TRAFFIC_LIGHT_RED'),
                                       ('lamp_amber_4.0', 'TRAFFIC_LIGHT_AMBER'), ('lamp_green_4.0', 'TRAFFIC_LIGHT_GREEN')])
def test_lamp_colour_real_frames(name, tag):
    d = detect(frame(name))
    assert tags(d) == [tag]                   # a lit lens in a housing is a lamp, never a STOP sign


def test_speed_digits_real_frame_with_mast_through_the_face():
    d = detect(frame('speed30_3.0'))
    assert 'SPEED_LIMIT_30' in tags(d)


def test_speed_far_gives_plain_speed_limit_never_a_wrong_number():
    d = detect(frame('speed30_4.5'))
    assert tags(d) == ['SPEED_LIMIT']


@pytest.mark.parametrize('name,colour', [('combo_red_0', 'TRAFFIC_LIGHT_RED'), ('combo_green_0', 'TRAFFIC_LIGHT_GREEN')])
def test_sign_and_lamp_in_one_frame_are_both_reported(name, colour):
    d = detect(frame(name))
    assert colour in tags(d) and 'SPEED_LIMIT_30' in tags(d)
    lamp = [x for x in d if x.kind == 'LIGHT'][0]
    sign = [x for x in d if x.kind == 'SPEED'][0]
    assert abs(lamp.cx - sign.cx) > 50 and lamp.dist_m > sign.dist_m      # own positions, own ranges


@pytest.mark.parametrize('i', range(6))
def test_empty_scene_gives_nothing(i):
    assert detect(frame('bg_%d' % i)) == []


def test_published_stop_range_keeps_the_old_basis():
    # state machine gates the halt on 0.35 m * fx / h_px of the bounding box, not on the true 0.45 m size
    d = detect(frame('stop_a_1.5'))[0]
    assert abs(d.dist_m - 0.35 * B.FX / d.h) < 0.02
    assert d.true_dist_m > d.dist_m


# ---------------------------------------------------------------- bench regression frames (maps 1-6, saved from the sim)
import glob   # noqa: E402

NEG = sorted(glob.glob(os.path.join(HERE, 'data', 'signs', 'neg_*.jpg')))
POS_STOP = sorted(glob.glob(os.path.join(HERE, 'data', 'signs', 'pos_stop_*.jpg')))
POS_RED = sorted(glob.glob(os.path.join(HERE, 'data', 'signs', 'pos_red_*.jpg')))


def _via_node_preprocessing(img):
    """The node detects on the illumination-adaptive copy of the frame, not on the raw one."""
    rclpy = pytest.importorskip('rclpy')
    from igvc_perception.camera_node import CameraPerceptionNode
    mine = not rclpy.ok()
    if mine:
        rclpy.init()
    n = CameraPerceptionNode()
    try:
        pb, pg, _ = n.preprocess_adaptive(img)
        return n.detect_signs_and_lights(pb, pg, None)
    finally:
        n.destroy_node()
        if mine:
            rclpy.shutdown()


@pytest.mark.parametrize('path', NEG)
def test_negative_frames_tunnel_bridge_start_give_nothing(path):
    img = cv2.imread(path)
    assert detect(img) == [], os.path.basename(path)


@pytest.mark.parametrize('path', POS_STOP)
def test_dark_stop_faces_are_stop_and_never_a_red_lamp(path):
    """Maps 3 / 5: the sign faces at yaw -1.57 render at V ~ 52. Map 1 tunnel (26.68, -2.60): the STOP sign seen through the tunnel exit was read
    as TRAFFIC_LIGHT_RED on 3285 frames (the rover held for ever)."""
    img = cv2.imread(path)
    for d in (detect(img), _via_node_preprocessing(img)):
        assert [x.tag for x in d] == ['STOP_SIGN'], (os.path.basename(path), tags(d))


@pytest.mark.parametrize('path', POS_RED)
def test_real_red_lamp_frames_still_give_red(path):
    img = cv2.imread(path)
    for d in (detect(img), _via_node_preprocessing(img)):
        assert 'TRAFFIC_LIGHT_RED' in tags(d) and 'STOP_SIGN' not in tags(d), (os.path.basename(path), tags(d))


def test_dim_red_sign_face_with_speckle_is_not_a_lens():
    img = frame('bg_1')
    rng = np.random.RandomState(3)
    sp = B.stop_sprite(rng)
    # a STOP face at V ~ 100 (the tunnel frame): colour-mask speckle around the lens threshold
    B.place(img, sp, 70, (320, 150), 0.0, 0.0, rng, gain=0.45)
    img = np.clip(img.astype(np.int16) + rng.randint(-6, 7, img.shape), 0, 255).astype(np.uint8)
    assert not [x for x in detect(img) if x.kind == 'LIGHT']


# ---------------------------------------------------------------- physical gates
def test_red_lamp_without_housing_and_brake_pair_are_nothing():
    rng = np.random.RandomState(5)
    for kind in ('lamp_red', 'brake_pair', 'cone', 'crate_red', 'payload', 'clothing', 'tape'):
        img = B.bg_frame('bg_1.jpg')
        B.place(img, B.neg_sprite(kind, rng), 120, (320, 150), 0.0, 0.0, rng)
        assert not [x for x in detect(img) if x.kind in ('STOP', 'LIGHT')], kind


def test_stop_sign_on_the_floor_is_rejected_by_the_height_band():
    img = B.bg_frame('bg_1.jpg')
    rng = np.random.RandomState(1)
    B.place(img, B.stop_sprite(rng), 60, (320, 306), 0.0, 0.0, rng)      # centre row 306 at 60 px = a 0.45 m sign lying at the ground
    assert not [x for x in detect(img) if x.kind == 'STOP']


# ---------------------------------------------------------------- per-sign consensus
def test_two_stop_signs_are_two_tracks_and_a_lamp_cannot_block_them():
    tr = sd.SignTracker(match_px=60, expire=3)
    mk = lambda tag, kind, x, y: sd.Det(tag, kind, x, y, 60, 60, 1.0, 1.0, 0.0)
    out0 = tr.update([mk('STOP_SIGN', 'STOP', 100, 100), mk('STOP_SIGN', 'STOP', 400, 120), mk('TRAFFIC_LIGHT_RED', 'LIGHT', 300, 80)])
    assert out0 == []                                         # nothing confirmed after one frame
    out1 = tr.update([mk('STOP_SIGN', 'STOP', 103, 101), mk('STOP_SIGN', 'STOP', 398, 121), mk('TRAFFIC_LIGHT_RED', 'LIGHT', 301, 80)])
    assert sorted((d.tag, round(d.cx)) for d in out1) == [('STOP_SIGN', 103), ('STOP_SIGN', 398), ('TRAFFIC_LIGHT_RED', 301)]
    assert len(tr.tracks) == 3


def test_track_survives_short_gap_but_needs_consecutive_frames_again():
    tr = sd.SignTracker(match_px=60, expire=3)
    mk = lambda x: sd.Det('STOP_SIGN', 'STOP', x, 100, 60, 60, 1.0, 1.0, 0.0)
    tr.update([mk(100)]); assert tr.update([mk(102)])
    assert tr.update([]) == [] and len(tr.tracks) == 1
    assert tr.update([mk(104)]) == []                         # streak restarted
    assert tr.update([mk(105)])


def test_digit_flicker_is_voted():
    tr = sd.SignTracker()
    mk = lambda t: sd.Det(t, 'SPEED', 200, 100, 60, 60, 1.0, 2.0, 0.0)
    tr.update([mk('SPEED_LIMIT_30')])
    out = tr.update([mk('SPEED_LIMIT')])
    assert out and out[0].tag == 'SPEED_LIMIT_30'


# ---------------------------------------------------------------- generated bank, TEST split
@pytest.fixture(scope='module')
def bank_result():
    return B.run_split(range(1000, 1200))


def test_bank_stop_recall_and_false_positives(bank_result):
    ok, n = bank_result['recall'][('STOP', 'near')]
    assert n >= 40 and ok / n >= 0.88, (ok, n)                # measured 93 % on the 400-frame test split (see report)
    assert bank_result['false']['STOP'] <= 3
    assert bank_result['neg_frames_with_det'] <= 2


def test_bank_speed_and_light_recall(bank_result):
    ok, n = bank_result['recall'][('SPEED', 'near')]
    assert ok / n >= 0.75, (ok, n)
    ok, n = bank_result['recall'][('LIGHT', 'near')]
    assert ok / n >= 0.70, (ok, n)


def test_bank_never_publishes_a_wrong_digit(bank_result):
    assert bank_result['digit']['wrong'] <= 1, bank_result['wrong_digits']


def test_bank_multi_sign_frames_report_every_sign():
    found = total = 0
    for seed in range(1000, 1100):
        img, gt, scen = B.make_frame(seed, 'multi_stop')
        if len(gt) < 2:
            continue
        tps, miss, false = B.match(detect(img), gt)
        found += len(tps)
        total += len(gt)
        assert len(set(id(d) for _, d in tps)) == len(tps)    # no detection claimed by two signs
    assert total >= 40 and found / total >= 0.7, (found, total)


# ---------------------------------------------------------------- CPU
def _time(fn, frames, rep=3):
    ts = []
    for img in frames * rep:
        t = time.perf_counter()
        fn(img)
        ts.append((time.perf_counter() - t) * 1000.0)
    return float(np.mean(ts)), float(np.max(ts))


def test_time_per_frame_roi_path_vs_full_frame_path():
    cfg = CFG
    full = lambda im: sd.detect_signs_and_lights_full(im, cfg, B.FX, B.PITCH, B.CAMZ, B.RED_CUT, B.LIGHT_CUT)
    share = []

    def roi(im):
        info = {}
        sd.detect_signs_and_lights(im, cfg, B.FX, B.PITCH, B.CAMZ, B.RED_CUT, B.LIGHT_CUT, info=info)
        share.append(info['stage2_px'] / float(info['frame_px']))
    sets = {'0 signs': [B.bg_frame('bg_%d.jpg' % i) for i in range(6)],
            '1 sign': [B.make_frame(s, 'stop')[0] for s in range(3000, 3012)]}
    many = []
    for s in range(4000, 4600):
        img, gt, scen = B.make_frame(s, ['mixed', 'multi_speed', 'multi_stop'][s % 3])
        if len(gt) >= 3:
            many.append(img)
        if len(many) >= 12:
            break
    many.append(frame('combo_red_0'))
    sets['3+ signs'] = many
    for name, fr in sets.items():
        share.clear()
        f_mean, f_max = _time(full, fr)
        r_mean, r_max = _time(roi, fr)
        print('%-9s full frame %.1f ms (max %.1f)   ROI path %.1f ms (max %.1f)   stage 2 looked at %.0f %% of the pixels'
              % (name, f_mean, f_max, r_mean, r_max, 100 * np.mean(share)))
        assert r_mean < 30.0                              # Pi 5 budget: well below one 15 Hz frame period
    assert r_mean < 25.0


# ---------------------------------------------------------------- QR only inside candidate boxes
def test_qr_candidate_boxes_find_the_code_and_not_the_empty_scene():
    q = cv2.imread(os.path.join(HERE, '..', 'src', 'igvc_simulation', 'textures', 'qr_cp01.png'))
    for i in range(6):
        area = sum((b[2] - b[0]) * (b[3] - b[1]) for b in sd.qr_candidate_boxes(cv2.cvtColor(frame('bg_%d' % i), cv2.COLOR_BGR2GRAY)))
        assert area < 0.15 * 640 * 360          # an empty scene may give a stray box (costs a decode there), never a big share of the frame
    for sz in (40, 60, 100, 180):
        img = frame('bg_1')
        img[100:100 + sz, 300:300 + sz] = cv2.resize(q, (sz, sz), interpolation=cv2.INTER_AREA)
        boxes = sd.qr_candidate_boxes(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
        m = int(0.1 * sz)          # the white quiet zone of the texture has no edges: the box may sit a few px inside
        assert any(b[0] <= 300 + m and b[1] <= 100 + m and b[2] >= 300 + sz - m and b[3] >= 100 + sz - m for b in boxes), (sz, boxes)


def test_qr_decode_in_boxes_equals_whole_frame_decode():
    rclpy = pytest.importorskip('rclpy')
    from igvc_perception.camera_node import CameraPerceptionNode
    mine = not rclpy.ok()
    if mine:
        rclpy.init()
    n = CameraPerceptionNode()
    try:
        q = cv2.imread(os.path.join(HERE, '..', 'src', 'igvc_simulation', 'textures', 'qr_cp01.png'))
        img = frame('bg_1')
        img[90:90 + 150, 330:330 + 150] = cv2.resize(q, (150, 150), interpolation=cv2.INTER_AREA)
        g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        whole = n.decode_qr_all_multi_tier(g, 640, 360, img)
        if not whole:
            pytest.skip('no QR decoder (pyzbar / cv2) reads the texture on this machine')
        n._qr_frame_n = 1
        roi = n._decode_qr_roi(g, 640, 360, img)
        assert [h[0] for h in roi] == [h[0] for h in whole]
        assert abs(roi[0][1] - whole[0][1]) < 0.06 and abs(roi[0][2] - whole[0][2]) < 0.06      # normalised to the FULL frame in both
        # an empty scene is decoded whole-frame only on 1 frame in qr_full_every_n
        calls = []
        n.decode_qr_all_multi_tier = lambda *a, **k: calls.append(1) or []
        empty = cv2.cvtColor(frame('bg_2'), cv2.COLOR_BGR2GRAY)
        n._qr_frame_n = 0
        for _ in range(20):
            n._decode_qr_roi(empty, 640, 360, None)
        assert len(calls) == 2
    finally:
        n.destroy_node()
        if mine:
            rclpy.shutdown()


# ---------------------------------------------------------------- camera_node wiring
def test_camera_node_lists_detections_and_keeps_single_tag_wrapper():
    rclpy = pytest.importorskip('rclpy')
    from igvc_perception.camera_node import CameraPerceptionNode
    mine = not rclpy.ok()
    if mine:
        rclpy.init()
    n = CameraPerceptionNode()
    try:
        img = frame('combo_red_0')
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        dets = n.detect_signs_and_lights(img, gray, img.copy())
        assert 'TRAFFIC_LIGHT_RED' in tags(dets) and 'SPEED_LIMIT_30' in tags(dets)
        assert n.detect_traffic_signs_and_signals(img) == 'SPEED_LIMIT_30'    # legacy one-tag view: speed sign before lamp
        assert n.detect_traffic_signs_and_signals(frame('lamp_amber_4.0')) == 'TRAFFIC_LIGHT_AMBER'
        # confirmed on the second frame, each on its own track
        n.sign_tracker = sd.SignTracker()
        assert n.sign_tracker.update(dets) == [] and len(n.sign_tracker.update(detect(img))) == 2
    finally:
        n.destroy_node()
        if mine:
            rclpy.shutdown()


def test_blurred_phone_stop_and_white_collar_do_not_trigger_red_light():
    import math
    angles = [math.radians(22.5 + 45 * k) for k in range(8)]
    pts = np.array([[int(320 + 35 * math.cos(a)), int(150 + 35 * math.sin(a))] for a in angles], np.int32)
    for v_red in (130, 150, 175, 200):
        phone = np.full((360, 640, 3), (120, 125, 130), dtype=np.uint8)
        cv2.rectangle(phone, (250, 70), (390, 230), (20, 20, 20), -1)
        cv2.fillPoly(phone, [pts], (20, 25, v_red))
        cv2.polylines(phone, [pts], True, (135, 135, 135), 2)
        cv2.putText(phone, 'STOP', (293, 158), cv2.FONT_HERSHEY_SIMPLEX, 0.72, (135, 135, 135), 3, cv2.LINE_AA)
        blurred = cv2.GaussianBlur(phone, (9, 9), 0)
        dets, rejects = sd.detect_signs_and_lights(blurred, CFG, B.FX, 0.0, B.CAMZ, B.RED_CUT, B.LIGHT_CUT)
        assert tags(dets) == ['STOP_SIGN'], (v_red, tags(dets))
        vis = blurred.copy()
        sd.draw(vis, dets, rejects, CFG)

    # White-collared red counter (O/P hole proxy) inside a dark red square must never read as a red light
    proxy = np.full((360, 640, 3), (185, 190, 185), dtype=np.uint8)
    cv2.rectangle(proxy, (245, 95), (395, 265), (10, 10, 65), -1)
    cv2.circle(proxy, (320, 180), 9, (20, 30, 245), -1)
    cv2.circle(proxy, (320, 180), 14, (245, 245, 245), 5)
    assert 'TRAFFIC_LIGHT_RED' not in tags(detect(proxy))


def test_washed_out_indoor_red_stop_sign_detected():
    import math
    angles = [math.radians(22.5 + 45 * k) for k in range(8)]
    pts = np.array([[int(320 + 80 * math.cos(a)), int(150 + 80 * math.sin(a))] for a in angles], np.int32)
    img = np.full((360, 640, 3), (170, 175, 180), dtype=np.uint8)
    col_s84 = tuple(int(c) for c in cv2.cvtColor(np.uint8([[[4, 84, 200]]]), cv2.COLOR_HSV2BGR)[0, 0])
    cv2.fillPoly(img, [pts], col_s84)
    cv2.putText(img, 'STOP', (265, 162), cv2.FONT_HERSHEY_SIMPLEX, 1.35, (240, 240, 240), 6, cv2.LINE_AA)
    assert tags(detect(img)) == ['STOP_SIGN']
