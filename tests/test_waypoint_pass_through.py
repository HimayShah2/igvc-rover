from igvc_planning.task_state_machine_node import crossed_waypoint

PREV, WP = (0.0, 0.0), (10.0, 0.0)   # leg along +x


def test_before_line():
    assert crossed_waypoint(PREV, WP, (9.5, 0.0), 0.8, 1.2) is False


def test_past_line_within_limits():
    assert crossed_waypoint(PREV, WP, (10.4, 0.3), 0.8, 1.2) is True


def test_past_but_too_far_laterally():
    assert crossed_waypoint(PREV, WP, (10.2, 0.9), 0.8, 2.0) is False


def test_past_but_beyond_radius():
    assert crossed_waypoint(PREV, WP, (11.5, 0.2), 0.8, 1.2) is False


def test_degenerate_leg():
    assert crossed_waypoint(WP, WP, (11.0, 0.0), 0.8, 1.2) is False


def test_diagonal_leg():
    assert crossed_waypoint((0, 0), (5, 5), (5.4, 5.4), 0.8, 1.2) is True
    assert crossed_waypoint((0, 0), (5, 5), (4.6, 4.6), 0.8, 1.2) is False
