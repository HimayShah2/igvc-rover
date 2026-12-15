"""Landmark map loader: drawing-frame origin, optional (low-trust) features off by default."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_localization'))
from igvc_localization import scan_match  # noqa: E402

F = os.path.join(os.path.dirname(__file__), '..', 'tools', 'real', 'routes', 'competition_2026_landmarks.yaml')


def test_default_has_only_the_pole_in_route_frame():
    segs, circ = scan_match.load_map(F)
    assert len(segs) == 0 and circ.shape == (1, 3)
    assert circ[0] == pytest.approx([5.5, 6.2, 0.03])            # drawing (7.0, 7.7) - (1.5, 1.5)


def test_optional_box_only_when_asked():
    segs, circ = scan_match.load_map(F, use_optional=True)
    assert len(segs) == 4 and len(circ) == 1
    assert segs[:, [0, 2]].min() == pytest.approx(6.2) and segs[:, [0, 2]].max() == pytest.approx(6.8)    # box 02 at route x 6.5 +- 0.3


def test_old_map_without_origin_unchanged(tmp_path):
    p = tmp_path / 'm.yaml'
    p.write_text('segments: [[0, 0, 1, 0]]\ncircles: [[2, 3, 0.1]]\n')
    segs, circ = scan_match.load_map(str(p))
    assert segs.tolist() == [[0, 0, 1, 0]] and circ.tolist() == [[2, 3, 0.1]]
