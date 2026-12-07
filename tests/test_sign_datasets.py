"""Real road-sign photos (GTSRB crops, GTSDB scenes) for the sign detector. The data lives OUTSIDE the repo
(/home/himayspc/igvc-data/signs, read only); the tests skip when it is missing (the RPi does not have it).
Subsets only (fast); the full report comes from tools/validation/signs/eval_datasets.py."""
import os
import sys

import pytest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, os.path.join(ROOT, 'tools', 'validation', 'signs'))
import eval_datasets as E   # noqa: E402

pytestmark = pytest.mark.skipif(not E.have_data(), reason='GTSRB data not found under %s' % E.DEFAULT_ROOT)


def test_gtsrb_report_half_subset():
    res = E.eval_gtsrb(E.DEFAULT_ROOT, size=80, max_crops=700)['report']
    stop = res.get('STOP', {})
    n = sum(stop.values())
    assert n >= 5 and stop.get('STOP', 0) / n >= 0.6, stop
    other = res.get('SPEED_OTHER', {})
    n = sum(other.values())
    bad = sum(v for k, v in other.items() if k in ('S20', 'S30', 'S50'))
    assert bad / n <= 0.2, other                   # a 60 / 80 / 100 / 120 sign must not become 20 / 30 / 50 often
    s50 = res.get('S50', {})
    assert s50.get('S20', 0) + s50.get('S30', 0) <= 0.1 * max(1, sum(s50.values())), s50      # never a wrong number of the three


@pytest.mark.skipif(not E.load_gtsdb(E.DEFAULT_ROOT), reason='GTSDB data not found')
def test_gtsdb_scene_subset():
    r = E.eval_gtsdb(E.DEFAULT_ROOT, max_scenes=250)
    ok, n = r['stats']['SPEED']
    assert n > 0 and ok / n >= 0.3, r['stats']
    assert r['fp']['STOP'] / max(1, r['images']) <= 0.4, r['fp']
