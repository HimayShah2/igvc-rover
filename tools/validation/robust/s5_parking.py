#!/usr/bin/env python3
"""S5 precision parking validation suite (tools/validation/robust/s5_parking.py).

Drives the existing rollout planner via /target_waypoint into the Stage 6 parking bay
centered at (42.0, -5.0), bounded by 4 pylons at x in [41.2, 42.8], y in [-5.7, -4.3].

Pass criteria (stated limits):
  - Rover stops with full 0.954 x 0.733 m footprint inside the bay [41.2, 42.8] x [-5.7, -4.3]
  - Final ground-truth position error <= 0.25 m
  - Final heading error <= 15.0 deg (relative to 0 rad bay axis)
  - Minimum clearance to every pylon and obstacle >= 0.07 m (planner safety margin)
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
from common import Rc
from harness import Sim, write_result

BAY_CENTER = (42.0, -5.0)
BAY_X = (41.2, 42.8)
BAY_Y = (-5.7, -4.3)
HALF_LEN = 0.954 / 2.0
HALF_WID = 0.733 / 2.0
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

        print("\n== S5 Precision Parking Suite (tools/validation/robust/s5_parking.py) ==")
        for name, (sx, sy, syaw), cone_xy in CASES:
            if cone_xy is not None:
                _spawn_or_move_cone(cone_xy[0], cone_xy[1])
                n.wait_sim(0.5)
            else:
                _remove_cone()

            n.teleport(sx, sy, syaw)
            n.wait_sim(1.0)
            m = n.drive_to(BAY_CENTER[0], BAY_CENTER[1], timeout_s=90.0, tol=POS_LIMIT_M, line_from=(sx, sy), yaw=0.0)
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
