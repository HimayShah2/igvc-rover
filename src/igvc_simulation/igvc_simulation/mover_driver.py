"""Kinematic patrol driver for the simulator worlds (2026-12-23, owner: every world mover must really move).

The worlds used gz TrajectoryFollower with 12-25 N on a 5 kg cylinder; static ground friction is 0.9 x 5 x 9.81 = 44 N, so no mover
ever moved. Each mover model now carries
    <igvc:patrol><speed>m/s</speed><loop>true</loop><waypoints><waypoint>x y</waypoint>...</waypoints></igvc:patrol>
(namespace declared on <sdf>; gz copies the custom element and ignores it) and a kinematic link without gravity. This node reads the world
file, and moves every such model along its waypoints at its speed with /world/<name>/set_pose, timed by the Gazebo SIMULATION clock
(/world/<name>/stats), so a slow real-time factor cannot make it jump. Loop true = back and forth along the closed polyline, false = once.
Block 2b: a waypoint may carry a dwell time and a leg speed, `<waypoint>x y dwell_s speed</waypoint>`: the mover stands dwell_s at it
each time it gets there, and drives the leg that starts at it at `speed` (default: the patrol speed). Stop-and-go and speed changes.
simulation.launch.py starts it when the world has patrols (launch argument mover_driver, default true). The test harness
(tools/validation/robust/harness.py) passes mover_driver:=false because its tests move the cylinders themselves.
"""
import math
import threading
import time
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node


def parse_patrols(path):
    """-> (world name, [(model name, [(x, y) or (x, y, dwell_s, leg speed), ...], speed, loop, z)]) from a world file. Namespace-agnostic:
    any element named 'patrol'. A waypoint with 3 or 4 values carries a dwell time (s) and the speed of the leg that starts at it."""
    root = ET.parse(path).getroot()
    world = root.find('world')
    wname = world.get('name') if world is not None else 'default'
    out = []
    for m in root.iter('model'):
        pat = next((c for c in m if c.tag == 'patrol' or c.tag.endswith('}patrol')), None)
        if pat is None:
            continue
        wps = [tuple(float(v) for v in w.text.split()[:4]) for w in pat.iter('waypoint')]
        if len(wps) < 2:
            continue
        speed = float(pat.findtext('speed') or 0.4)
        loop = (pat.findtext('loop') or 'true').strip().lower() == 'true'
        pose = [float(v) for v in (m.findtext('pose') or '0 0 0.4').split()]
        out.append((m.get('name'), wps, speed, loop, pose[2] if len(pose) > 2 else 0.4))
    return wname, out


def position_at(wps, speed, t, loop=True):
    """Position after t s at `speed` along the polyline (closed back to the start when loop). Waypoints with a dwell / leg speed
    (x, y, dwell_s[, speed]): the timed version (stands dwell_s at the waypoint, the leg from it at its own speed)."""
    if any(len(w) > 2 for w in wps):
        return _timed_position(wps, speed, t, loop)
    wps = [w[:2] for w in wps]
    pts = list(wps) + [wps[0]] if loop else list(wps)
    legs = [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:])]
    total = sum(legs)
    if total <= 0.0:
        return pts[0]
    d = (speed * t) % total if loop else min(speed * t, total)
    for (a, b), L in zip(zip(pts, pts[1:]), legs):
        if d <= L:
            f = d / L if L > 0 else 0.0
            return a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])
        d -= L
    return pts[-1]


def _timed_position(wps, speed, t, loop):
    pts = list(wps) + [wps[0]] if loop else list(wps)
    segs = []                        # (t0, t1, a, b): moving a -> b, or standing at a when a == b
    tt = 0.0
    for i, (a, b) in enumerate(zip(pts, pts[1:])):
        v = a[3] if len(a) > 3 and a[3] > 0.0 else speed
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        if L > 0.0:
            segs.append((tt, tt + L / v, a[:2], b[:2]))
            tt += L / v
        dw = b[2] if len(b) > 2 else 0.0
        if dw > 0.0 and not (not loop and i == len(pts) - 2):
            segs.append((tt, tt + dw, b[:2], b[:2]))
            tt += dw
    if not segs or tt <= 0.0:
        return pts[0][0], pts[0][1]
    tq = t % tt if loop else min(t, tt)
    for t0, t1, a, b in segs:
        if tq <= t1:
            f = (tq - t0) / (t1 - t0) if t1 > t0 else 0.0
            return a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])
    return pts[-1][0], pts[-1][1]


class MoverDriver(Node):
    def __init__(self):
        super().__init__('mover_driver')
        self.declare_parameter('world_file', '')
        self.declare_parameter('rate_hz', 50.0)
        # ms to wait for the set_pose reply. The pose is applied without waiting for it; a 200 ms wait per call (the s3 harness value)
        # made each mover jump every ~0.4 s (staircase motion that the LiDAR tracker rightly rejects as track jumps)
        self.declare_parameter('reply_timeout_ms', 5)
        path = str(self.get_parameter('world_file').value)
        self.world, self.patrols = parse_patrols(path) if path else ('default', [])
        self.running = True
        self.t_sim = None
        if not self.patrols:
            self.get_logger().info(f'mover_driver: no <igvc:patrol> movers in {path}: idle')
            return
        from gz.transport13 import Node as GzNode
        from gz.msgs10.pose_pb2 import Pose
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.world_stats_pb2 import WorldStatistics
        self.gz, self.Pose, self.Boolean = GzNode(), Pose, Boolean
        self.gz.subscribe(WorldStatistics, f'/world/{self.world}/stats', self._stats)
        for nm, wps, v, loop, _ in self.patrols:
            self.get_logger().info(f'mover_driver: {nm} {"patrols" if loop else "walks once"} {wps} at {v:.2f} m/s (set_pose, sim clock)')
        self.th = threading.Thread(target=self._loop, daemon=True)
        self.th.start()

    def _stats(self, msg):
        self.t_sim = msg.sim_time.sec + msg.sim_time.nsec * 1e-9

    def _loop(self):
        period = 1.0 / max(float(self.get_parameter('rate_hz').value), 1.0)
        tmo = int(self.get_parameter('reply_timeout_ms').value)
        last = None
        while self.running:
            t = self.t_sim
            if t is not None and t != last:
                last = t
                for nm, wps, v, loop, z in self.patrols:
                    x, y = position_at(wps, v, t, loop)
                    m = self.Pose()
                    m.name, m.position.x, m.position.y, m.position.z, m.orientation.w = nm, x, y, z, 1.0
                    self.gz.request(f'/world/{self.world}/set_pose', m, self.Pose, self.Boolean, tmo)
            time.sleep(period)

    def destroy_node(self):
        self.running = False
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MoverDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
