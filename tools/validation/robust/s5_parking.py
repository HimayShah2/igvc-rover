#!/usr/bin/env python3
"""S5 precision parking validation suite (tools/validation/robust/s5_parking.py).

Drives the existing rollout planner via /target_waypoint into the Stage 6 parking bay
centered at (42.0, -5.0), bounded by 4 pylons at x in [41.2, 42.8], y in [-5.7, -4.3].

Pass criteria (stated limits):
  - Rover stops with full footprint (robot_geometry.yaml, 0.98 x 0.71 m) inside the bay [41.2, 42.8] x [-5.7, -4.3]
  - Final ground-truth position error <= 0.25 m
  - Final heading error <= 15.0 deg (relative to 0 rad bay axis)
  - Minimum clearance to every pylon and obstacle >= 0.07 m (planner safety margin)

Procedure per case: pre-align at PRE_ALIGN (outside the pylons, yaw 0, via /target_heading), then creep to the bay
centre with /speed_limit 0.15 m/s (latched) and /target_heading yaw 0 for the bay. A case ends when the rover is settled
(speed < 0.02 m/s and yaw rate < 0.05 rad/s for 1.0 s, ground truth) within the 0.25 m position limit of the bay centre, or on timeout.
"""

import math
import os
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(__file__))
import harness
if "IGVC_TEST_DOMAIN" in os.environ:
    harness.DOMAIN = os.environ["IGVC_TEST_DOMAIN"]

import rclpy
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'sim2d'))
from scan2d import geometry as _geometry  # noqa: E402  (robot_geometry.yaml of this source tree)
_G = _geometry()
from common import Rc, clearance
from harness import Sim, write_result

BAY_CENTER = (42.0, -5.0)
PRE_ALIGN = (39.6, -5.0)          # outside the pylons (x < 41.2), on the bay axis
# The planner stops about 0.2 m short of a waypoint (goal_tolerance 0.15 m, stops by rollout), and a 180 deg turn on the spot
# drifts a skid-steer rover. So the pre-align only needs to be roughly there, roughly aligned; the bay leg is the judged one.
PRE_ALIGN_NEAR_M, PRE_ALIGN_YAW_DEG = 0.45, 15.0
# The cone at x=40.2 sits inside the footprint of a rover at the default pre-align (front edge 40.08 m): unreachable.
PRE_ALIGN_FOR = {"cone_in_way": (38.6, -5.0)}
CREEP_MPS = 0.15
SETTLE_SPEED, SETTLE_RATE, SETTLE_S = 0.02, 0.05, 1.0
BAY_X = (41.2, 42.8)
BAY_Y = (-5.7, -4.3)
HALF_LEN = _G['footprint_length'] / 2.0
HALF_WID = _G['footprint_width'] / 2.0
POS_LIMIT_M = 0.25
YAW_LIMIT_DEG = 15.0
SAFETY_MARGIN_M = 0.07

# (case_name, start(x, y, yaw), spawn_cone_xy_or_None)
CASES = [
    ("straight",       (39.5, -5.0, 0.0),      None),
    ("yaw_20deg",      (39.5, -5.0, 0.35),     None),
    ("lateral_0.3m",   (39.5, -4.7, 0.0),      None),
    ("reversed_start", (39.5, -5.0, math.pi),  None),
    ("from_ramp_side", (37.8, -3.6, -0.45),    None),
    ("cone_in_way",    (38.8, -5.0, 0.0),      (40.2, -5.0)),
]


def _footprint_inside_bay(x: float, y: float, yaw: float) -> bool:
    c, s = math.cos(yaw), math.sin(yaw)
    for lx in (-HALF_LEN, HALF_LEN):
        for ly in (-HALF_WID, HALF_WID):
            wx = x + c * lx - s * ly
            wy = y + s * lx + c * ly
            if not (BAY_X[0] <= wx <= BAY_X[1] and BAY_Y[0] <= wy <= BAY_Y[1]):
                return False
    return True


def _settle_leg(n, goal, heading_yaw, near_m, yaw_tol_deg, timeout_s, hd_pub, trace):
    """Publish goal + /target_heading; end when ground-truth settled near the goal (and aligned), or on timeout.
    Appends samples to `trace`. Returns True if settled."""
    from geometry_msgs.msg import PoseStamped, Twist, Vector3
    hd = Vector3(); hd.x, hd.y, hd.z = float(goal[0]), float(goal[1]), float(heading_yaw)
    hd_pub.publish(hd)
    wp = PoseStamped(); wp.header.frame_id = 'odom'
    wp.pose.position.x, wp.pose.position.y = float(goal[0]), float(goal[1])
    t0, w0 = n.sim_now(), time.time()
    win = []                                              # (t, x, y, yaw) over the last SETTLE_S
    while n.sim_now() - t0 < timeout_s and time.time() - w0 < timeout_s * 6 + 10:
        wp.header.stamp = n.get_clock().now().to_msg(); n.wp_pub.publish(wp)
        rclpy.spin_once(n, timeout_sec=0.04)
        p = n.rover()
        if p is None:
            continue
        t, x, y, yaw = n.sim_now(), p[0], p[1], p[3]
        cl, who = clearance((x, y, yaw), n.obstacles, n.dyn_circle())
        trace.append(dict(t=t, x=x, y=y, yaw=yaw, z=p[2], roll=0.0, pitch=0.0, clr=cl, who=who))
        win.append((t, x, y, yaw)); win = [q for q in win if t - q[0] <= SETTLE_S]
        if t - win[0][0] < SETTLE_S - 0.1 or math.hypot(goal[0] - x, goal[1] - y) > near_m:
            continue
        path = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(win, win[1:])) / SETTLE_S
        dyaw = sum(abs(math.atan2(math.sin(b[3] - a[3]), math.cos(b[3] - a[3]))) for a, b in zip(win, win[1:])) / SETTLE_S
        yerr = abs(math.degrees(math.atan2(math.sin(yaw - heading_yaw), math.cos(yaw - heading_yaw))))
        if path < SETTLE_SPEED and dyaw < SETTLE_RATE and yerr <= yaw_tol_deg:
            n.cmd_pub.publish(Twist())
            return True
    n.cmd_pub.publish(Twist())
    return False


def _spawn_or_move_cone(x: float, y: float) -> None:
    sdf = (
        '<sdf version="1.8"><model name="s5_approach_cone"><static>true</static>'
        f'<pose>{x} {y} 0.2 0 0 0</pose><link name="l"><collision name="c">'
        '<geometry><cylinder><radius>0.12</radius><length>0.4</length></cylinder></geometry>'
        '</collision><visual name="v"><geometry><cylinder><radius>0.12</radius><length>0.4</length></cylinder>'
        '</geometry><material><diffuse>1 0.4 0 1</diffuse></material></visual></link></model></sdf>'
    )
    subprocess.run(
        [
            "gz", "service", "-s", "/world/igvc_arena/create",
            "--reqtype", "gz.msgs.EntityFactory", "--reptype", "gz.msgs.Boolean",
            "--timeout", "3000", "--req", f'sdf: {sdf!r}'.replace("'", '"') if False else f'sdf: "{sdf.replace(chr(34), chr(92)+chr(34))}"',
        ],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False,
    )


def _remove_cone() -> None:
    subprocess.run(
        [
            "gz", "service", "-s", "/world/igvc_arena/remove",
            "--reqtype", "gz.msgs.Entity", "--reptype", "gz.msgs.Boolean",
            "--timeout", "3000", "--req", 'name: "s5_approach_cone", type: MODEL',
        ],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False,
    )


def main() -> int:
    gz_part = os.environ.get("IGVC_GZ_PARTITION", "robust_tests")
    sim = Sim(
        stack=True,
        extra_env={"GZ_PARTITION": gz_part},
        log_dir=os.environ.get("S5_LOGS"),
        node_params={"local_planner_node": ["traversable_zones:=[17.3,-3.2,23.8,-1.8]"]},
    )
    os.environ["GZ_PARTITION"] = gz_part
    rclpy.init()
    results = []
    try:
        sim.start()
        time.sleep(4.0)
        n = Rc(sim.gt)
        n.spin_for(2.0)
        from geometry_msgs.msg import Vector3
        from std_msgs.msg import Float32
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        hd_pub = n.create_publisher(Vector3, '/target_heading', latched)
        speed_pub = n.create_publisher(Float32, '/speed_limit', latched)

        print("\n== S5 Precision Parking Suite (tools/validation/robust/s5_parking.py) ==")
        for name, (sx, sy, syaw), cone_xy in CASES:
            if cone_xy is not None:
                _spawn_or_move_cone(cone_xy[0], cone_xy[1])
                n.wait_sim(0.5)
            else:
                _remove_cone()

            n.teleport(sx, sy, syaw)
            n.wait_sim(1.0)
            trace = []
            lim = Float32(); lim.data = 0.0; speed_pub.publish(lim)                    # uncapped for the approach
            _settle_leg(n, PRE_ALIGN_FOR.get(name, PRE_ALIGN), 0.0, PRE_ALIGN_NEAR_M, PRE_ALIGN_YAW_DEG, 90.0, hd_pub, trace)
            lim.data = CREEP_MPS; speed_pub.publish(lim)                              # latched creep cap for the bay
            reached = _settle_leg(n, BAY_CENTER, 0.0, POS_LIMIT_M, 8.0, 90.0, hd_pub, trace)   # judged limit: a stall at 0.28 m is not 'settled'
            lim.data = 0.0; speed_pub.publish(lim)
            n.last_trace = trace
            m = n._metrics(trace, BAY_CENTER, (sx, sy), reached)
            n.wait_sim(1.0)

            rx, ry, ryaw = n.rover_xyyaw()
            yaw_err_deg = abs(math.degrees(math.atan2(math.sin(ryaw), math.cos(ryaw))))
            inside = _footprint_inside_bay(rx, ry, ryaw)
            clr = m.get("min_clearance", -1.0)
            ok = (
                bool(m.get("reached"))
                and m.get("final_err", 99.0) <= POS_LIMIT_M
                and yaw_err_deg <= YAW_LIMIT_DEG
                and inside
                and clr >= SAFETY_MARGIN_M
            )

            rec = dict(
                case=name,
                passed=bool(ok),
                reached=bool(m.get("reached")),
                final_err_m=round(float(m.get("final_err", 99.0)), 3),
                yaw_err_deg=round(yaw_err_deg, 2),
                inside_bay=bool(inside),
                min_clearance_m=round(float(clr), 3),
                clr_obstacle=m.get("clr_obstacle"),
                duration_sim_s=round(float(m.get("duration_sim_s", 0.0)), 1),
            )
            if not ok:
                rec["trace_summary"] = [
                    (round(q["t"], 1), round(q["x"], 2), round(q["y"], 2), round(q["yaw"], 2))
                    for i, q in enumerate(n.last_trace)
                    if i % max(1, len(n.last_trace) // 10) == 0
                ]
            results.append(rec)
            print(
                f"  [{'PASS' if ok else 'FAIL'}] {name:<16} | err={rec['final_err_m']:.3f}m "
                f"yaw={rec['yaw_err_deg']:.1f}deg inside={inside} clr={rec['min_clearance_m']:.3f}m({rec['clr_obstacle']})",
                flush=True,
            )

        _remove_cone()
        n.destroy_node()
    finally:
        rclpy.shutdown()
        sim.stop()

    out_dir = os.environ.get("ROBUST_RESULTS", os.path.join(os.path.dirname(__file__), "results"))
    write_result(os.path.join(out_dir, "s5_parking.json"), results)
    passed = sum(1 for r in results if r["passed"])
    print(f"S5_PARKING: {passed}/{len(results)} passed")
    return 0 if passed == len(results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
