"""mover_zone: the mover stack runs only on route legs to waypoints tagged "Dynamic zone" (with movers_enabled), never with movers off."""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'igvc_planning'))
from igvc_planning.mover_zone import MoverZoneGate, load_route_waypoints, tagged_points  # noqa: E402

ROUTE = os.path.join(os.path.dirname(__file__), '..', 'tools', 'real', 'routes', 'block2_dynamic_segment.yaml')


def test_route_file_tags():
    wps = load_route_waypoints(ROUTE)
    pts = tagged_points(wps)
    assert len(wps) >= 3 and len(pts) >= 1
    assert all(any(abs(x - w[0]) < 1e-9 and abs(y - w[1]) < 1e-9 and 'dynamic zone' in w[2].lower() for w in wps) for x, y in pts)


def test_missing_route_has_no_zones():
    assert load_route_waypoints('') == [] and load_route_waypoints('/nonexistent/route.yaml') == []


def test_movers_off_is_off_everywhere():
    g = MoverZoneGate([(5.0, 0.0)])
    assert g.update(False, (5.0, 0.0), busy=True) == (False, None)


def test_no_tags_means_everywhere_when_enabled():
    g = MoverZoneGate([])
    assert g.update(True, (1.0, 2.0))[0] and g.update(True, None)[0]


def test_zone_follows_the_target_and_holds_while_busy():
    g = MoverZoneGate([(10.0, 0.0)], match_m=0.25)
    assert g.update(True, (4.0, 0.0)) == (False, None)
    assert g.update(True, (10.1, 0.05)) == (True, 'ENTER')
    assert g.update(True, (16.0, 0.0), busy=True) == (True, None)     # dash in progress: kept on
    assert g.update(True, (16.0, 0.0), busy=False) == (False, 'EXIT')
    assert g.update(True, (16.0, 0.0), busy=True) == (False, None)    # busy alone never switches it on


def test_tag_is_case_insensitive_and_configurable():
    wps = [(0, 0, 'Leg 1'), (4, 0, 'DYNAMIC ZONE crossing'), (8, 0, 'movers here')]
    assert tagged_points(wps) == [(4, 0)]
    assert tagged_points(wps, 'movers') == [(8, 0)]
    assert tagged_points(wps, '') == []
