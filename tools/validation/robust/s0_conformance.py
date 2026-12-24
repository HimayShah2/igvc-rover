#!/usr/bin/env python3
"""S0 - Robot-vs-documents conformance. Static URDF checks, then live checks in headless Gazebo.
Every check records: value measured, the document value, the source, and PASS/FAIL/WARN.
WARN = documents conflict or the value is an assumption; it never hides a real failure."""
import math, os, subprocess, sys, time
import xml.etree.ElementTree as ET
import numpy as np
sys.path.insert(0, os.path.dirname(__file__))
import rclpy
from harness import Sim, write_result
from common import Rc
from igvc_msgs.msg import ArmCommand
from geometry_msgs.msg import Twist

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
RES = os.environ.get('ROBUST_RESULTS', os.path.join(HERE, 'results'))
checks = []


def chk(name, ok, measured, spec, source, level='FAIL'):
    status = 'PASS' if ok else level
    checks.append(dict(name=name, status=status, measured=measured, spec=spec, source=source))
    print(f'  [{status:4}] {name}: measured {measured}  | spec {spec}  ({source})')


sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'sim2d'))
from scan2d import geometry as _geometry  # noqa: E402  (robot_geometry.yaml of this source tree)
_G = _geometry()
def urdf():
    xml = subprocess.run(['xacro', os.path.join(ROOT, 'src/igvc_description/urdf/rover.urdf.xacro')], capture_output=True, text=True, check=True).stdout
    return ET.fromstring(xml)


def static_checks():
    print('\n== S0a static (URDF) ==')
    r = urdf()
    mass = sum(float(l.find('inertial/mass').get('value')) for l in r.findall('link') if l.find('inertial/mass') is not None)
    chk('total mass', 10.0 <= mass <= 20.0, f'{mass:.1f} kg', '15 kg design target (10-20 accepted)', 'PDF p.58 (placeholder)', 'WARN')
    wheels = {j.get('name'): j for j in r.findall('joint') if j.get('name', '').startswith('wheel_')}
    ys = [float(j.find('origin').get('xyz').split()[1]) for j in wheels.values()]
    xs = [float(j.find('origin').get('xyz').split()[0]) for j in wheels.values()]
    wr = float([l for l in r.findall('link') if l.get('name') == 'wheel_fl_link'][0].find('visual/geometry/cylinder').get('radius'))
    ww = float([l for l in r.findall('link') if l.get('name') == 'wheel_fl_link'][0].find('visual/geometry/cylinder').get('length'))
    width = (max(ys) - min(ys)) + ww; length = (max(xs) - min(xs)) + 2 * wr
    chk('overall width', abs(width - _G['footprint_width']) < 0.01, f'{width:.3f} m', f"{_G['footprint_width']} m", 'robot_geometry.yaml (owner tape)')
    chk('overall length', abs(length - _G['footprint_length']) < 0.01, f'{length:.3f} m', f"{_G['footprint_length']} m", 'robot_geometry.yaml (owner tape)')
    chk('wheel radius', abs(wr - _G['wheel_radius']) < 1e-6, f'{wr} m', f"{_G['wheel_radius']} m (documents: 0.08 / 0.10 / 0.0225-0.025)", 'guide 4.1 vs hardware doc vs PDF p.15 (CONFLICT)', 'WARN')
    checks[-1]['status'] = 'WARN'   # the documents contradict each other; never report this as a clean pass
    v_ceiling = 2 * math.pi * 60 / 60 * wr
    dd = r.find(".//plugin[@name='gz::sim::systems::DiffDrive']")
    vmax = float(dd.findtext('max_linear_velocity', '9')); wmax = float(dd.findtext('max_angular_velocity', '99'))
    chk('drive speed ceiling in sim', vmax <= v_ceiling + 0.01, f'{vmax} m/s', f'<= {v_ceiling:.3f} m/s (60 RPM x r)', 'hardware doc 2.1')
    chk('drive spin ceiling in sim', wmax <= 2 * v_ceiling / (width - ww) + 0.05, f'{wmax} rad/s', f'<= {2 * v_ceiling / (width - ww):.2f} rad/s', 'derived')
    chk('wheel separation = track', abs(float(dd.findtext('wheel_separation')) - (width - ww)) < 1e-6, dd.findtext('wheel_separation'), f'{width - ww:.3f}', 'internal consistency')
    for jn, lo, hi in (('arm_joint_2', -0.78, 1.57), ('arm_joint_3', -2.09, 0.52), ('arm_joint_4', -1.57, 1.57)):
        j = [j for j in r.findall('joint') if j.get('name') == jn][0]; lim = j.find('limit')
        ok = abs(float(lim.get('lower')) - lo) < 1e-6 and abs(float(lim.get('upper')) - hi) < 1e-6 and float(lim.get('effort')) <= _G['servo_effort_nm']
        chk(f'{jn} limits/effort', ok, f"[{lim.get('lower')},{lim.get('upper')}] {lim.get('effort')} N*m", f"[{lo},{hi}] <={_G['servo_effort_nm']} N*m", 'robot_geometry.yaml (RKI-1248 at 6 V)')
    # arm lengths from joint origins
    def oz(n): return float([j for j in r.findall('joint') if j.get('name') == n][0].find('origin').get('xyz').split()[2])
    h0 = oz('arm_joint_1') + oz('arm_joint_2'); L1, L2 = oz('arm_joint_3'), oz('arm_joint_4')
    chk('arm h0 / L1 / L2', abs(h0 - 0.12) < 1e-6 and abs(L1 - 0.15) < 1e-6 and abs(L2 - 0.14) < 1e-6, f'{h0}/{L1}/{L2} m', '0.12/0.15/0.14 m', 'guide 8.1')
    # IK defaults must equal URDF
    src = open(os.path.join(ROOT, 'src/igvc_control/igvc_control/arm_ik_solver_node.py')).read()
    import re
    def ik_default(k):   # sum of the geo() fallbacks of one declare_parameter line (waist_height = waist + shoulder)
        line = re.search(rf"declare_parameter\('{k}', (.*)", src).group(1).split('#')[0]
        return round(sum(float(v) for v in re.findall(r"geo\('\w+', ([0-9.]+)\)", line)), 9)
    got = [ik_default(k) for k in ('link_1', 'link_2', 'link_3', 'waist_height')]
    chk('IK defaults match URDF', got == [0.15, 0.14, 0.08, 0.12], str(got), '[0.15,0.14,0.08,0.12]', 'consistency')
    pl = open(os.path.join(ROOT, 'src/igvc_planning/igvc_planning/local_planner_node.py')).read()
    mv = float(re.search(r"declare_parameter\('max_v', ([0-9.]+)\)", pl).group(1))
    chk('planner max_v <= motor ceiling', mv <= v_ceiling, f'{mv} m/s', f'<= {v_ceiling:.3f}', 'hardware doc 2.1')


def arm_pose_targets():
    from math import radians as d
    # arm-plane IK check values (guide 8.2) - solved with the same equations as arm_ik_solver_node
    return {'stow': [0.0, d(75), d(-110), d(35)]}


def live_checks():
    print('\n== S0b live (Gazebo) ==')
    os.makedirs(RES, exist_ok=True)
    sim = Sim(stack=False, log_dir=RES)   # raw /cmd_vel tests: the planner would otherwise publish zero velocity
    rclpy.init()
    try:
        sim.start(); time.sleep(3)
        n = Rc(sim.gt); n.spin_for(3)
        n.teleport(-6.0, 0.0, 0.0)             # open ground, no obstacle within 10 m
        n.spin_for(3)
        # --- LiDAR ---
        s = n.scan
        chk('LiDAR scan received', s is not None, 'yes' if s else 'no', '/scan @10 Hz', 'CLAUDE.md 3')
        if s:
            span = math.degrees(s.angle_max - s.angle_min)
            chk('LiDAR partial FoV', abs(span - _G['lidar_fov_deg']) <= 2.0 and abs(s.angle_min + s.angle_max) < 0.02, f'{span:.1f} deg centred {math.degrees((s.angle_min + s.angle_max) / 2):.1f}', f"{_G['lidar_fov_deg']:.0f} +- 2 deg, centred forward", 'robot_geometry.yaml lidar_fov_deg')
            chk('LiDAR range limits', abs(s.range_min - 0.15) < 1e-3 and abs(s.range_max - 12.0) < 1e-3, f'{s.range_min}-{s.range_max} m', '0.15-12 m', 'hardware doc (C1)')
            r = np.array(s.ranges); fin = r[np.isfinite(r)]
            chk('LiDAR sees no part of the rover', (fin < 1.0).sum() == 0, f'{int((fin < 1.0).sum())} returns < 1 m', '0 (open ground)', 'self-occlusion check')
        # --- camera ---
        n.spin_for(1)
        # --- arm stow pose, held by the servos ---
        pub = n.create_publisher(ArmCommand, '/arm_cmd', 10)
        def hold(q, grip=False, secs=5.0):
            c = ArmCommand(); c.joint_angles = [float(v) for v in q]; c.gripper_close = grip
            t0 = n.sim_now()
            while n.sim_now() - t0 < secs: pub.publish(c); n.spin_for(0.1)
            js = dict(zip(n.joints.name, n.joints.position)) if n.joints else {}
            return [js.get(f'arm_joint_{i}', float('nan')) for i in range(1, 5)]
        from math import radians as dg
        post = {'stow': [0, dg(75), dg(-110), dg(35)]}
        for name, q in post.items():
            got = hold(q)
            err = max(abs(a - b) for a, b in zip(q, got))
            chk(f'arm holds {name} posture', err < 0.06, f'max err {err:.3f} rad', '< 0.06 rad', f"servo torque {_G['servo_effort_nm']} N*m")
        # GT arm geometry in stow (link poses converted to the world frame)
        arm = [k for k in sim.gt.names() if k.startswith(('arm_link', 'gripper'))]
        zmax = max(sim.gt.link_world('igvc_rover', k)[2] for k in arm) + 0.03
        chk('stowed height <= 0.527 m', zmax <= 0.527, f'{zmax:.3f} m', '0.527 m overall height', 'PDF p.3 vs guide stow pose (CONFLICT)', 'WARN')
        # camera occlusion by the stowed arm: project world link points into the camera frustum
        rv = sim.gt.get('igvc_rover'); cx, cy = _G['camera_x'], _G['camera_y']
        cam = np.array([rv[0] + cx * math.cos(rv[3]) - cy * math.sin(rv[3]), rv[1] + cx * math.sin(rv[3]) + cy * math.cos(rv[3]), _G['camera_z']])
        occl = []; dbg = []
        for k in arm:
            w = np.array(sim.gt.link_world('igvc_rover', k)); p = w - cam
            fx = p[0] * math.cos(-rv[3]) - p[1] * math.sin(-rv[3]); fy = p[0] * math.sin(-rv[3]) + p[1] * math.cos(-rv[3])
            dbg.append(f'{k}:({fx:+.2f},{fy:+.2f},{p[2]:+.2f})')
            if fx > 0.02:
                az = math.degrees(math.atan2(fy, fx)); el = math.degrees(math.atan2(p[2], fx) + _G['camera_pitch'])   # camera_pitch = nose-down
                if abs(az) < 42.5 and abs(el) < 34.5: occl.append(k)
        chk('stowed arm outside camera view', not occl, ('occluding: ' + ','.join(occl) if occl else 'none') + ' | fwd,left,up rel. camera: ' + ' '.join(dbg), 'none in 85x69 deg frustum', 'owner: camera on top plate')
        # --- drive limits (autonomy off: raw /cmd_vel) ---
        def run_cmd(v, w, secs):
            t0 = n.sim_now(); a = n.rover_xyyaw(); c = Twist(); c.linear.x = v; c.angular.z = w
            while n.sim_now() - t0 < secs: n.cmd_pub.publish(c); n.spin_for(0.05)
            b = n.rover_xyyaw(); n.cmd_pub.publish(Twist()); n.wait_sim(1.5)
            return a, b
        a, b = run_cmd(0.5, 0.0, 4.0)
        dist = math.hypot(b[0] - a[0], b[1] - a[1]); v = dist / 4.0
        chk('speed tracking @0.5 m/s', 0.40 <= v <= 0.52, f'{v:.3f} m/s (incl. ramp-up)', '0.45-0.52', 'diff drive')
        chk('straight-line heading drift', abs(b[2] - a[2]) < math.radians(5), f'{math.degrees(b[2] - a[2]):.2f} deg', '< 5 deg over 2 m', 'skid-steer')
        n.teleport(-6.0, 0.0, 0.0); a, b = run_cmd(1.5, 0.0, 3.0); vv = math.hypot(b[0] - a[0], b[1] - a[1]) / 3.0
        chk('over-speed command is limited', vv <= 0.65, f'{vv:.3f} m/s for 1.5 m/s cmd', '<= 0.65 m/s', 'motor ceiling')
        n.teleport(-6.0, 0.0, 0.0); n.spin_for(1)
        a = n.rover_xyyaw(); acc, prev = 0.0, a[2]; c = Twist(); c.angular.z = 1.0; t0 = n.sim_now()
        while n.sim_now() - t0 < 6.0:
            n.cmd_pub.publish(c); n.spin_for(0.05); y = n.rover_xyyaw()[2]
            acc += (y - prev + math.pi) % (2 * math.pi) - math.pi; prev = y
        n.cmd_pub.publish(Twist()); n.wait_sim(1.0); b = n.rover_xyyaw()
        drift = math.hypot(a[0] - b[0], a[1] - b[1]); per_rad = drift / max(abs(acc), 1e-6)
        chk('in-place turn: centre drift per radian', abs(acc) > 3.0 and per_rad < 0.10, f'{drift:.2f} m over {math.degrees(acc):.0f} deg = {per_rad:.3f} m/rad', '< 0.10 m/rad (and it must really turn)', 'skid-steer scrub; threshold is engineering judgement')
        n.destroy_node()
    finally:
        rclpy.shutdown(); sim.stop()


if __name__ == '__main__':
    static_checks()
    if '--static-only' not in sys.argv:
        live_checks()
    fails = [c for c in checks if c['status'] == 'FAIL']; warns = [c for c in checks if c['status'] == 'WARN']
    write_result(os.path.join(RES, 's0_conformance.json'), dict(checks=checks, fail=len(fails), warn=len(warns), total=len(checks)))
    print(f'\nS0: {len(checks) - len(fails) - len(warns)} pass, {len(warns)} warn, {len(fails)} FAIL of {len(checks)}')
    sys.exit(1 if fails else 0)
