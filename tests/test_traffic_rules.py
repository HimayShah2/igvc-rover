"""traffic_rules.py: every sign / signal tag maps to exactly one class; signs and signals never share a class."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_planning'))
from igvc_planning import traffic_rules as tr  # noqa: E402


@pytest.mark.parametrize('tag,key,fam', [
    ('STOP_SIGN', 'stop', 'SIGN'), ('SPEED_LIMIT', 'speed', 'SIGN'), ('SPEED_LIMIT_30', 'speed', 'SIGN'),
    ('ARROW_LEFT', 'turn_left', 'SIGN'), ('ARROW_RIGHT', 'turn_right', 'SIGN'), ('SIGN_PARKING', 'parking', 'SIGN'),
    ('TRAFFIC_LIGHT_RED', 'red', 'SIGNAL'), ('TRAFFIC_LIGHT_AMBER', 'amber', 'SIGNAL'), ('TRAFFIC_LIGHT_GREEN', 'green', 'SIGNAL'),
    ('SIGNAL:RED', 'red', 'SIGNAL'), ('SIGN:STOP', 'stop', 'SIGN'), ('signal/yellow', 'amber', 'SIGNAL')])
def test_traffic_sign_and_signal_classes(tag, key, fam):
    r = tr.classify(tag)
    assert r.key == key and r.family == fam


@pytest.mark.parametrize('tag', ['SHARED', 'CENTERED', 'LEFT', 'ZEBRA_CROSSING', 'TRAFFIC_CONE', 'PAYLOAD_RED', 'route=LEFT', ''])
def test_non_traffic_tags_are_not_classes(tag):
    assert tr.classify(tag) is None


def test_stop_sign_is_never_a_signal_and_red_signal_never_a_sign():
    assert tr.classify('STOP_SIGN').family == tr.SIGN
    assert tr.classify('TRAFFIC_LIGHT_RED').family == tr.SIGNAL
    assert tr.classify('TRAFFIC_LIGHT_RED').key != tr.classify('STOP_SIGN').key


def test_every_class_has_a_rule_and_action():
    rules = tr.default_rules()
    assert set(rules) == set(tr.CLASSES)
    assert rules['stop'].pole_min_m == 1.2 and rules['stop'].pole_max_m == 1.8 and rules['stop'].cooldown_s == 10.0
    assert rules['amber'].confirm >= 4


def test_speed_cap_and_bearing():
    assert tr.speed_cap_mps(30) == 0.30 and tr.speed_cap_mps(0) == 0.30 and tr.speed_cap_mps(90) == 0.60
    assert tr.read_bearing(2.0, 0.0) == 0.0 and tr.read_bearing(1.0, 1.0) == tr.read_bearing(5.0, 5.0)


def test_confirmer_classes_are_independent():
    c = tr.Confirmer()
    assert not c.hit('stop', 0.0, 2, 0.8)
    assert not c.hit('green', 0.1, 2, 5.0)
    assert c.hit('stop', 0.2, 2, 0.8)
    assert not c.hit('stop', 5.0, 3, 0.8)          # gap > window: restarts
