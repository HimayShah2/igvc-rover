"""ROS client + ground-truth metrics shared by all robust stage tests."""
import math, os, re, subprocess, time
import xml.etree.ElementTree as ET
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, Twist
from sensor_msgs.msg import Imu, JointState, LaserScan, Image
from std_srvs.srv import Trigger
from igvc_msgs.msg import ObstacleList, QRDetection, CheckpointCorrection

SDF = os.path.join(os.path.dirname(__file__), '..', '..', '..', 'src', 'igvc_simulation', 'worlds', 'igvc_arena.sdf')
# Rover footprint in base_footprint frame (wheel extents; LiDAR overhang is inside this): half of robot_geometry.yaml footprint_length /
# footprint_width (Block 2b; was 0.477 / 0.3665 = the old 0.954 x 0.733 m document footprint)
def _geo_half():
    try:
        import yaml
        with open(os.path.join(os.path.dirname(__file__), '..', '..', '..', 'src', 'igvc_description', 'config', 'robot_geometry.yaml')) as f:
            g = yaml.safe_load(f)['robot_geometry']
        return float(g['footprint_length']) / 2.0, float(g['footprint_width']) / 2.0
    except Exception:
        return 0.49, 0.355


ROVER_HX, ROVER_HY = _geo_half()
OBSTACLE_RE = re.compile(r'^(cone_|barrel_|crate_|tunnel_wall|decision_signpost|branch_divider|stop_sign|traffic_signal|'
                         r'speed_limit_sign|sign_turn|parking_pylon|start_gate|payload_pedestal|underpass|bridge_curb|narrow_bridge)')


def _pose6(text):
    v = [float(t) for t in (text or '0 0 0 0 0 0').split()]
    return v + [0.0] * (6 - len(v))


def _compose(parent, child):
    px, py, pz, _, _, pyaw = parent
    cx, cy, cz, _, _, cyaw = child
    c, s = math.cos(pyaw), math.sin(pyaw)
    return (px + c * cx - s * cy, py + s * cx + c * cy, pz + cz, 0, 0, pyaw + cyaw)


def load_obstacles(sdf_path=SDF):
    """Static collision shapes (2D, yaw-only) of every obstacle-like model in the world file.
    Returns list of dicts: kind 'circle' (x,y,r) or 'box' (x,y,hx,hy,yaw), plus name and z-range."""
    root = ET.parse(sdf_path).getroot()
    out = []
    for model in root.iter('model'):
        name = model.get('name')
        if not OBSTACLE_RE.match(name):
            continue
        mpose = _pose6(model.findtext('pose'))
        for link in model.findall('link'):
            lname = link.get('name')
            if name == 'narrow_bridge' and not lname.startswith('curb'):
                continue                      # deck and ramps are drivable surface, not obstacles
            lpose = _compose(mpose, _pose6(link.findtext('pose')))
            for col in link.findall('collision'):
                cp = _compose(lpose, _pose6(col.findtext('pose')))
                geom = col.find('geometry')
                z0 = cp[2]
                if geom.find('cylinder') is not None:
                    r = float(geom.findtext('cylinder/radius')); h = float(geom.findtext('cylinder/length'))
                    out.append(dict(name=name, kind='circle', x=cp[0], y=cp[1], r=r, zlo=z0 - h / 2, zhi=z0 + h / 2))
                elif geom.find('box') is not None:
                    sx, sy, sz = [float(v) for v in geom.findtext('box/size').split()]
                    out.append(dict(name=name, kind='box', x=cp[0], y=cp[1], hx=sx / 2, hy=sy / 2, yaw=cp[5],
                                    zlo=z0 - sz / 2, zhi=z0 + sz / 2))
    return out


def _rect_poly(cx, cy, hx, hy, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[cx + c * dx - s * dy, cy + s * dx + c * dy] for dx, dy in ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy))])


def _seg_dist(p, a, b):
    ab = b - a; t = max(0.0, min(1.0, float(np.dot(p - a, ab)) / max(float(np.dot(ab, ab)), 1e-12)))
    return float(np.linalg.norm(p - (a + t * ab)))


def _inside(poly, p):
    sign = None
    for i in range(4):
        a, b = poly[i], poly[(i + 1) % 4]
        cr = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
        if abs(cr) < 1e-12: continue
        if sign is None: sign = cr > 0
        elif sign != (cr > 0): return False
    return True


def poly_dist(P, Q):
    """Distance between two convex quads (0 if overlapping)."""
    if any(_inside(P, q) for q in Q) or any(_inside(Q, p) for p in P):
        return 0.0
    d = 1e9
    for i in range(4):
        for p in P: d = min(d, _seg_dist(p, Q[i], Q[(i + 1) % 4]))
        for q in Q: d = min(d, _seg_dist(q, P[i], P[(i + 1) % 4]))
    return d


def clearance(rover_xy_yaw, obstacles, extra_circles=(), z=None):
    """Smallest gap (m) between rover footprint and any obstacle. 0 means contact/overlap."""
    x, y, yaw = rover_xy_yaw
    rp = _rect_poly(x, y, ROVER_HX, ROVER_HY, yaw)
    best, who = 1e9, None
    for o in obstacles:
        if abs(o['x'] - x) > 3 or abs(o['y'] - y) > 3:
            continue
        if o['kind'] == 'circle':
            c = np.array([o['x'], o['y']]); d = 0.0 if _inside(rp, c) else min(_seg_dist(c, rp[i], rp[(i + 1) % 4]) for i in range(4))
            d = max(0.0, d - o['r'])
        else:
            d = poly_dist(rp, _rect_poly(o['x'], o['y'], o['hx'], o['hy'], o['yaw']))
        if d < best: best, who = d, o['name']
    for name, (cx, cy, r) in extra_circles:
        c = np.array([cx, cy]); d = 0.0 if _inside(rp, c) else min(_seg_dist(c, rp[i], rp[(i + 1) % 4]) for i in range(4))
        d = max(0.0, d - r)
        if d < best: best, who = d, name
    return best, who


ARM_PT_R = 0.04          # m: arm link / gripper thickness used for the arm contact check
ARM_SKIP = ('payload_pedestal',)   # the pick touches its own payload by design


def arm_clearance(rover_xy_yaw, obstacles, joints):
    """Smallest gap (m) between the ARM (elbow, wrist, grasp centre, finger tips) and any obstacle whose height range the arm point
    reaches. The footprint rectangle in clearance() covers wheels, chassis and mounts; the arm can leave it (fingers about 0.05 m
    in front of the footprint when stowed, much more while reaching). joints: sensor_msgs/JointState. -> (gap, name)."""
    if joints is None:
        return 1e9, None
    try:
        from igvc_perception.arm_view import arm_points_base
        q = dict(zip(joints.name, joints.position))
        q4 = [q['arm_joint_1'], q['arm_joint_2'], q['arm_joint_3'], q['arm_joint_4']]
    except Exception:
        return 1e9, None
    pts = arm_points_base(q4)               # base, shoulder, elbow, wrist, grasp centre (base_link frame)
    gx, gy, gz = pts[-1]; wx_, wy_, wz_ = pts[-2]
    d = math.sqrt(max((gx - wx_) ** 2 + (gy - wy_) ** 2 + (gz - wz_) ** 2, 1e-12))
    tip = (gx + (gx - wx_) / d * 0.07, gy + (gy - wy_) / d * 0.07, gz + (gz - wz_) / d * 0.07)   # finger tips beyond the grasp centre
    x, y, yaw = rover_xy_yaw
    c, s = math.cos(yaw), math.sin(yaw)
    best, who = 1e9, None
    for (bx, by, bz) in (pts[2], pts[3], pts[4], tip):
        px, py = x + c * bx - s * by, y + s * bx + c * by
        for o in obstacles:
            if o['name'] in ARM_SKIP or abs(o['x'] - px) > 3 or abs(o['y'] - py) > 3:
                continue
            if o['zhi'] < bz - ARM_PT_R or o['zlo'] > bz + ARM_PT_R:
                continue
            if o['kind'] == 'circle':
                g = max(0.0, math.hypot(px - o['x'], py - o['y']) - o['r'])
            else:
                cc, ss = math.cos(o['yaw']), math.sin(o['yaw'])
                lx = (px - o['x']) * cc + (py - o['y']) * ss; ly = -(px - o['x']) * ss + (py - o['y']) * cc
                g = math.hypot(max(abs(lx) - o['hx'], 0.0), max(abs(ly) - o['hy'], 0.0))
            g = max(0.0, g - ARM_PT_R)
            if g < best: best, who = g, o['name']
    return best, who


def rpy_of(q):
    sinr = 2 * (q.w * q.x + q.y * q.z); cosr = 1 - 2 * (q.x * q.x + q.y * q.y)
    sinp = max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))
    return math.atan2(sinr, cosr), math.asin(sinp)


class Rc(Node):
    def __init__(self, gt, world=None):
        super().__init__('robust_test_client', parameter_overrides=[
            rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
        self.gt = gt
        self.obstacles = load_obstacles(world or SDF)      # `world`: a variant file whose obstacles differ from the stock arena
        self.est = None; self.imu = None; self.scan = None; self.joints = None
        self.dyn = None; self.qr_log = []; self.cp_log = []; self.obs = None
        self.create_subscription(PoseStamped, '/pose', lambda m: setattr(self, 'est', m), 10)
        self.create_subscription(Imu, '/imu/data', lambda m: setattr(self, 'imu', m), 10)
        self.create_subscription(LaserScan, '/scan', lambda m: setattr(self, 'scan', m), qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', lambda m: setattr(self, 'joints', m), 10)
        self.create_subscription(ObstacleList, '/obstacle_list', lambda m: setattr(self, 'obs', m), 10)
        self.create_subscription(ObstacleList, '/dynamic_obstacles', lambda m: setattr(self, 'dyn', m), 10)
        self.create_subscription(QRDetection, '/qr_detection', lambda m: self.qr_log.append((time.time(), m.tag_id)), 10)
        self.create_subscription(CheckpointCorrection, '/checkpoint_correction', lambda m: self.cp_log.append(m) if m.checkpoint_id != 200 else None, 10)
        self.wp_pub = self.create_publisher(PoseStamped, '/target_waypoint', 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.cp_pub = self.create_publisher(CheckpointCorrection, '/checkpoint_correction', 10)
        self.pickup = self.create_client(Trigger, '/arm/execute_pickup')
        self.stow = self.create_client(Trigger, '/arm/stow')

    # ---- time -------------------------------------------------------------------------------------------
    def sim_now(self): return self.get_clock().now().nanoseconds * 1e-9

    def spin_for(self, wall_s):
        t0 = time.time()
        while time.time() - t0 < wall_s: rclpy.spin_once(self, timeout_sec=0.02)

    def wait_sim(self, sim_s, wall_cap=None):
        t0, w0 = self.sim_now(), time.time(); cap = wall_cap or sim_s * 6 + 5
        while self.sim_now() - t0 < sim_s and time.time() - w0 < cap: rclpy.spin_once(self, timeout_sec=0.02)

    # ---- ground truth ------------------------------------------------------------------------------------
    def rover(self):
        p = self.gt.get('igvc_rover'); return None if p is None else p
    def rover_xyyaw(self):
        p = self.rover(); return (p[0], p[1], p[3])
    def dyn_circle(self):
        p = self.gt.get('dynamic_obstacle'); return [] if p is None else [('dynamic_obstacle', (p[0], p[1], 0.25))]

    # ---- actions ----------------------------------------------------------------------------------------
    def teleport(self, x, y, yaw=0.0, z=0.15, sync=True):
        req = f'name: "igvc_rover", position: {{x: {x}, y: {y}, z: {z}}}, orientation: {{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}'
        ok = False
        for _ in range(4):
            r = subprocess.run(['gz', 'service', '-s', '/world/igvc_arena/set_pose', '--reqtype', 'gz.msgs.Pose', '--reptype',
                                'gz.msgs.Boolean', '--timeout', '5000', '--req', req], stdout=subprocess.PIPE,
                               stderr=subprocess.DEVNULL, check=False)
            if b'true' in r.stdout: ok = True; break
            time.sleep(0.3)
        if sync:    # teleporting breaks dead-reckoning continuity, so re-seed the estimator exactly once (documented limitation)
            cp = CheckpointCorrection(); cp.checkpoint_id = 99; cp.x = float(x); cp.y = float(y)
            hold = PoseStamped(); hold.header.frame_id = 'odom'; hold.pose.position.x = float(x); hold.pose.position.y = float(y)
            t0 = time.time()
            while time.time() - t0 < 1.5:
                hold.header.stamp = self.get_clock().now().to_msg()
                self.cp_pub.publish(cp); self.wp_pub.publish(hold); self.cmd_pub.publish(Twist())
                rclpy.spin_once(self, timeout_sec=0.05)
        self.spin_for(0.6)
        return ok

    def drive_to(self, gx, gy, timeout_s=60.0, tol=0.30, line_from=None, stop_s=1.0, publish_as=None, yaw=None, yaw_tol_deg=8.0, yaw_wait_s=30.0):
        """Send waypoint, stop when GROUND-TRUTH distance < tol. Returns trace + metrics."""
        wp = PoseStamped(); wp.header.frame_id = 'odom'; wp.pose.position.x = float((publish_as or (gx, gy))[0]); wp.pose.position.y = float((publish_as or (gx, gy))[1])  # publish_as: deliberately wrong waypoint
        trace = []; t0 = self.sim_now(); w0 = time.time(); reached = False; t_reach = None
        if yaw is not None:                          # same latched topic the state machine uses for parking
            from geometry_msgs.msg import Vector3
            from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
            if not hasattr(self, 'hd_pub'):
                self.hd_pub = self.create_publisher(Vector3, '/target_heading', QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            hd = Vector3(); hd.x, hd.y, hd.z = float(gx), float(gy), float(yaw); self.hd_pub.publish(hd)
        sx, sy, _ = self.rover_xyyaw(); line_from = line_from or (sx, sy)
        while self.sim_now() - t0 < timeout_s and time.time() - w0 < timeout_s * 6 + 10:
            wp.header.stamp = self.get_clock().now().to_msg(); self.wp_pub.publish(wp)
            rclpy.spin_once(self, timeout_sec=0.04)
            p = self.rover()
            if p is None: continue
            x, y, yaw = p[0], p[1], p[3]
            roll, pitch = rpy_of(p[4])
            cl, who = clearance((x, y, yaw), self.obstacles, self.dyn_circle())
            trace.append(dict(t=self.sim_now() - t0, x=x, y=y, yaw=yaw, z=p[2], roll=roll, pitch=pitch, clr=cl, who=who))
            if math.hypot(gx - x, gy - y) < tol:
                reached = True
                if yaw is None: break
                if t_reach is None: t_reach = self.sim_now()
                err = abs(math.degrees(math.atan2(math.sin(yaw - p[3]), math.cos(yaw - p[3]))))
                if err < yaw_tol_deg or self.sim_now() - t_reach > yaw_wait_s: break
        # come to rest and measure residual motion
        hold = PoseStamped(); hold.header.frame_id = 'odom'
        self.cmd_pub.publish(Twist())
        self.last_trace = trace
        return self._metrics(trace, (gx, gy), line_from, reached)

    def _metrics(self, tr, goal, line_from, reached):
        if not tr: return dict(reached=False, error='no ground truth')
        ax, ay = line_from; bx, by = goal; L = max(1e-6, math.hypot(bx - ax, by - ay))
        lat = max(abs((bx - ax) * (ay - p['y']) - (ax - p['x']) * (by - ay)) / L for p in tr)
        last = tr[-1]
        return dict(reached=reached, final_err=math.hypot(goal[0] - last['x'], goal[1] - last['y']), max_lat_dev=lat,
                    min_clearance=min(p['clr'] for p in tr), clr_obstacle=min(tr, key=lambda p: p['clr'])['who'],
                    max_abs_roll_deg=math.degrees(max(abs(p['roll']) for p in tr)),
                    max_abs_pitch_deg=math.degrees(max(abs(p['pitch']) for p in tr)),
                    max_z=max(p['z'] for p in tr), duration_sim_s=last['t'], samples=len(tr),
                    final=(last['x'], last['y'], last['yaw']))
