"""Three 20 x 20 x 20 cm cubes in a 1.76 m lane (owner 2026-12-20): a LiDAR scan with three small clusters must reach the planner and the
obstacle node. scan_min_intensity (6.0) drops weak ground grazes (intensity 2-5), a cube face returns more than that. Synthetic scan, real node code."""
import math
import os
import sys

import numpy as np
import pytest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path[:0] = [os.path.join(ROOT, 'src', 'igvc_planning'), os.path.join(ROOT, 'src', 'igvc_perception')]
pytest.importorskip('rclpy')

LIDAR_X = 0.28
CUBE = 0.20
# cube centres in base_link (x ahead, y left): 0.6-1.0 m apart along the lane, at 0.5 / 1.6 / 2.6 m from the LiDAR, all inside 3 m
CUBES = [(0.9, 0.25), (1.6, -0.25), (2.5, 0.30)]
CUBE_I, GROUND_I = 12.0, 3.0


def make_scan(cubes=CUBES, cube_i=CUBE_I, ground=True, inc_deg=0.72, half_fov_deg=80.0):
    from sensor_msgs.msg import LaserScan
    n = int(round(2 * half_fov_deg / inc_deg)) + 1
    a0 = -math.radians(half_fov_deg)
    inc = math.radians(inc_deg)
    ranges = np.full(n, np.inf)
    inten = np.zeros(n)
    for i in range(n):
        a = a0 + i * inc
        dx, dy = math.cos(a), math.sin(a)
        for cx, cy in cubes:                       # ray vs axis-aligned square (slab test), lidar at (LIDAR_X, 0)
            lo = [cx - LIDAR_X - CUBE / 2, cy - CUBE / 2]
            hi = [cx - LIDAR_X + CUBE / 2, cy + CUBE / 2]
            t0, t1 = 0.0, 1e9
            for d, l, h in ((dx, lo[0], hi[0]), (dy, lo[1], hi[1])):
                if abs(d) < 1e-9:
                    if not (l <= 0.0 <= h):
                        t0, t1 = 1e9, -1.0
                else:
                    ta, tb = sorted((l / d, h / d))
                    t0, t1 = max(t0, ta), min(t1, tb)
            if t0 <= t1 and t0 > 0.0 and t0 < ranges[i]:
                ranges[i], inten[i] = t0, cube_i
        if ground and not np.isfinite(ranges[i]) and abs(math.degrees(a)) < 12.0:
            ranges[i], inten[i] = 1.4, GROUND_I    # weak ground graze straight ahead (tilted beam)
    m = LaserScan()
    m.angle_min, m.angle_max, m.angle_increment = a0, a0 + (n - 1) * inc, inc
    m.range_min, m.range_max = 0.15, 12.0
    m.ranges = [float(r) for r in ranges]
    m.intensities = [float(v) for v in inten]
    return m


def clusters(pts, gap=0.25):
    out, cur = [], [pts[0]]
    for p, q in zip(pts, pts[1:]):
        if math.hypot(q[0] - p[0], q[1] - p[1]) < gap:
            cur.append(q)
        else:
            out.append(cur)
            cur = [q]
    return out + [cur]


def make_node(cls_path, extra=()):
    import rclpy
    if rclpy.ok():
        rclpy.shutdown()
    rclpy.init(args=['--ros-args', '-p', 'scan_min_intensity:=6.0', *extra])
    mod, name = cls_path
    return getattr(__import__(mod, fromlist=[name]), name)()


def test_planner_keeps_three_cubes_and_drops_the_ground_graze():
    n = make_node(('igvc_planning.local_planner_node', 'LocalPlannerNode'))
    try:
        n.scan_tilted = False
        n.scan_cb(make_scan())
        pts = n.scan_pts
        cl = clusters(pts[np.argsort(np.arctan2(pts[:, 1], pts[:, 0] - LIDAR_X))])
        assert len(cl) == 3, f'expected 3 cube clusters, got {len(cl)}'
        assert all(len(c) >= 3 for c in cl), [len(c) for c in cl]
        assert not np.any(np.isclose(np.hypot(pts[:, 0] - LIDAR_X, pts[:, 1]), 1.4, atol=0.02)), 'ground graze (intensity 3) must be dropped'
        for (cx, cy), c in zip(sorted(CUBES), sorted(cl, key=lambda c: c[0][0])):
            m = np.mean(c, axis=0)
            assert abs(m[0] - (cx - CUBE / 2)) < 0.12 and abs(m[1] - cy) < 0.15      # centroid on the cube front face
    finally:
        n.destroy_node()


def test_obstacle_node_publishes_three_obstacles():
    n = make_node(('igvc_perception.lidar_obstacle_node', 'LidarObstacleNode'))
    got = []
    n.obs_pub.publish = lambda msg: got.append(msg)
    try:
        n.scan_callback(make_scan())
        assert len(got[-1].obstacles) == 3, [(round(o.x, 2), round(o.y, 2)) for o in got[-1].obstacles]
        assert all(0.05 < o.radius < 0.25 for o in got[-1].obstacles)
    finally:
        n.destroy_node()


def test_a_cube_with_a_return_below_the_threshold_would_be_dropped():
    """Documents the limit: a very dark / oblique face with intensity < scan_min_intensity is filtered like the ground graze."""
    n = make_node(('igvc_planning.local_planner_node', 'LocalPlannerNode'))
    try:
        n.scan_tilted = False
        n.scan_cb(make_scan(cube_i=4.0, ground=False))
        assert n.scan_pts.shape[0] == 0
        n.scan_cb(make_scan(cube_i=6.0, ground=False))
        assert n.scan_pts.shape[0] > 6
    finally:
        n.destroy_node()


def test_pitch_range_gate_keeps_cubes_within_3_m_up_to_2_deg_nose_down():
    from igvc_planning.local_planner_node import pitch_range_gate
    h = 0.14                                                   # planner lidar_h = wheel_radius 0.09 + 0.05
    assert pitch_range_gate(math.radians(0.5), h, 1.0) == math.inf
    assert pitch_range_gate(math.radians(2.0), h, 1.0) > 3.0   # 0.9 * 0.14 / tan 2 deg = 3.6 m
    assert pitch_range_gate(math.radians(4.0), h, 1.0) < 2.0   # beyond 4 deg nose down the far cubes are gated on purpose


def test_footprint_fit_between_cubes_and_tape():
    """Lane 1.76 m, body 0.733 m, cube 0.20 m. A cube at lateral d leaves the open side 0.88 - 0.10 + |d| = 0.78 + |d| (tape centre line to the cube face)."""
    from igvc_planning.local_planner_node import side_choice
    body, margin, edge = 0.733, 0.07, 0.05
    assert 0.78 > body                                           # a centred cube: bare body fits with 0.047 m spare in total
    assert 0.78 < body + margin + edge                           # but not with the planner margins (0.853 m): the soft pass crosses the tape by 0.073 m
    side, kind, room, cross = side_choice([0.0], [0.10], 0.0, 0.88, body / 2, margin, edge)
    assert kind == 'outside' and abs(cross - 0.073) < 0.01
    for d in (0.08, 0.15, 0.25, 0.30):                           # cube off the centre by >= 0.073 m: legal gap on the far side
        side, kind, room, cross = side_choice([d], [0.10], d, 0.88, body / 2, margin, edge)
        assert kind == 'inside' and side == -1.0 and room >= 0.0


def test_camera_blocks_reach_the_planner_obstacles_for_1_5_s():
    """/camera/obstacles (base_link) is merged into the planner obstacle array and dropped after camera_obs_memory_s."""
    from geometry_msgs.msg import PoseStamped
    from igvc_msgs.msg import Obstacle, ObstacleList
    n = make_node(('igvc_planning.local_planner_node', 'LocalPlannerNode'))
    try:
        ps = PoseStamped()
        ps.pose.orientation.w = 1.0
        n.current_pose = ps
        ol = ObstacleList()
        o = Obstacle()
        o.x, o.y, o.radius = 1.2, 0.3, 0.14
        ol.obstacles.append(o)
        n.cam_obs_cb(ol)
        now = n.get_clock().now().nanoseconds * 1e-9
        obs = n._update_memory(0.0, 0.0, 0.0, now)
        assert obs.shape[0] == 1 and abs(obs[0, 0] - 1.2) < 1e-6 and abs(obs[0, 1] - 0.3) < 1e-6 and abs(obs[0, 2] - 0.14) < 1e-6
        assert n._update_memory(0.0, 0.0, 0.0, now + 2.0).shape[0] == 0
    finally:
        n.destroy_node()
