from igvc_planning.stop_pole import match_stop_pole as m

L = 0.28   # lidar_x; ranges below are hypot(x + L, y), window 1.2 .. 1.8 m


def test_pole_present():
    assert m([(1.3, 0.1, 0.07)], 2.0, 0.1, lidar_x=L)


def test_pole_absent():
    assert not m([], 2.0, 0.1, lidar_x=L)


def test_wrong_side():
    assert not m([(1.0, -0.8, 0.07)], 2.0, 1.0, lidar_x=L)


def test_too_far_and_too_near():
    assert not m([(2.5, 0.1, 0.07)], 2.0, 0.1, lidar_x=L)
    assert not m([(0.5, 0.1, 0.07)], 2.0, 0.1, lidar_x=L)


def test_too_wide_is_a_wall_not_a_pole():
    assert not m([(1.3, 0.1, 0.30)], 2.0, 0.1, lidar_x=L)


def test_lateral_clause():
    assert m([(1.2, 0.8, 0.07)], 0.5, 0.3, lidar_x=L)
