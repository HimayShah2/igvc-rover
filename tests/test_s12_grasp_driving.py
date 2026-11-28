"""S12 grasp-while-driving test: pure parts (log parsing, stop metrics, pass rule). No Gazebo."""
import importlib.util
import os

_P = os.path.join(os.path.dirname(__file__), '..', 'tools', 'validation', 'robust', 's12_grasp_driving.py')
_spec = importlib.util.spec_from_file_location('s12_grasp_driving', _P)
s12 = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(s12)


def test_cases():
    assert len(s12.CASES) == 6
    assert sorted({c[1] for c in s12.CASES}) == [0.30, 0.45, 0.60] and sorted({c[2] for c in s12.CASES}) == [0.0, 0.4]


def test_parse_log():
    txt = 'x\n[task] payload trigger: halted at range 2.31 m\nEntering PAYLOAD_GRASP\nVision grasp: aligned, target\n'
    assert s12.parse_log(txt) == (True, 2.31, True, True, False)
    late = 'Reached: CP5: Payload Station\npayload trigger: halted at range 1.0 m\n'
    assert s12.parse_log(late)[2] is False
    assert s12.parse_log('nothing')[:3] == (False, None, None)


def test_stop_metrics():
    # 0.5 m/s until t=10, then decelerates to rest over 1 s (0.25 m), 20 Hz samples
    tr, x = [], 0.0
    for i in range(400):
        t = i * 0.05
        v = 0.5 if t < 10 else max(0.0, 0.5 - 0.5 * (t - 10))
        x += v * 0.05
        tr.append((t, x, 0.0))
    v0, d, i = s12.stop_metrics(tr, 10.0)
    assert abs(v0 - 0.5) < 0.02 and 0.2 < d < 0.32 and i is not None
    assert s12.stop_metrics(tr, None) == (None, None, None)


def test_judge():
    ok = dict(fired=True, min_clr=0.1, lifted=True, used_vision=True, fell_back=False, outcome='secured', on_holding=True, arm_reset=True)
    assert s12.judge(ok)
    for k, v in (('fired', False), ('min_clr', 0.0), ('lifted', False), ('used_vision', False), ('fell_back', True),
                 ('outcome', 'failed'), ('on_holding', False), ('arm_reset', False)):
        assert not s12.judge({**ok, k: v})
