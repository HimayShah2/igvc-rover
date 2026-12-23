"""Block 5 / 6 glue for task_state_machine_node (2026-12-23). The logic is in the pure modules route_block.py and finish_zone.py; this class
holds the parameters, two extra subscriptions on EXISTING topics (/obstacle_list, /dynamic_obstacles; no new topic) and the hooks:

  RouteRecovery(node, route_data)   after the route is loaded: reads `alternates` and `finish_zone`, appends the finish return route
  navigate_tick(now_s, rx, ry)      every NAVIGATE tick before the waypoint-clear / arrival code; True = this tick was handled (return)

Everything is OFF for a route without the new keys (route_block_mode 'auto'), so the existing routes and benches are unchanged.
Decisions are logged only (task_state_machine_node log): "ROUTE BLOCKED", "ALTERNATE", "GRID FALLBACK", "FINISH".
"""
import math

from geometry_msgs.msg import Twist
from igvc_msgs.msg import ObstacleList

from igvc_planning import route_block as RB
from igvc_planning import finish_zone as FZ
from igvc_planning.grasp_plan import lidar_to_world

SKIP_BLOCK = ('Parking', 'Decision Zone', 'Payload', 'Bridge', 'Tunnel')      # special legs: never judged


class RouteRecovery:
    def __init__(self, node, route_data):
        self.n = node
        d = route_data or {}
        P = node.declare_parameter
        # Block 5
        P('route_block_mode', 'auto')          # auto = on when the route has `alternates` (or route_block_grid_fallback is true); on; off
        P('route_block_corridor_half_m', 0.88)  # m: lane half width the gap is measured in (local_planner lane_half_width)
        P('route_block_lookahead_m', 4.0)       # m: corridor length ahead of the rover (cut at the target waypoint)
        P('route_block_persist_s', 3.0)         # s: blocked this long before it counts (planner escape starts after 6 s)
        P('route_block_min_scans', 5)           # LiDAR scans that saw it blocked inside the window
        P('route_block_static_m', 0.4)          # m: the barrier point may move this much inside the window (a mover moves more)
        P('route_block_mover_excl_m', 0.5)      # m: LiDAR circles this close to a /dynamic_obstacles track are not obstacles here
        P('route_block_mem_s', 1.5)             # s: odom memory of LiDAR circles (the 230 deg view may look away briefly)
        P('route_block_suspect_speed_mps', 0.15)  # speed cap while a block is suspected (time to confirm before the barrier)
        P('route_block_cooldown_s', 5.0)        # s after a switch before the next judgement
        P('route_block_grid_fallback', True)    # no alternate: grid route over the memory + venue map
        P('route_block_map_file', '')           # venue map YAML (soft_map.py format: segments are walls for the grid route); '' = memory only
        P('route_block_grid_max_half_m', 15.0)  # widened horizon: grid half size up to this (normal planner grid 4 m)
        # Block 6
        P('finish_slow_radius_m', 1.5)
        P('finish_speed_mps', 0.15)
        P('finish_stop_tol_m', 0.10)
        P('finish_margin_m', 0.05)              # every footprint corner this far inside the zone (estimated pose)
        P('finish_timeout_s', 40.0)
        P('finish_drift_frac', 0.03)            # ASSUMED flow + IMU drift per metre since the last fix, for the logged stop-error estimate
        gp = lambda k: node.get_parameter(k).value
        self.gp = gp
        main_names = [str(w[2]) for w in node.waypoints]
        self.alternates = RB.parse_alternates(d.get('alternates'), main_names)
        self.zone = FZ.FinishZone.from_yaml(d.get('finish_zone'))
        mode = str(gp('route_block_mode')).lower()
        self.block_on = mode == 'on' or (mode == 'auto' and bool(self.alternates))
        self.map_segs = []
        mf = str(gp('route_block_map_file')).strip()
        if mf:
            from igvc_planning.soft_map import load_soft_map
            self.map_segs = [tuple(s) for s in load_soft_map(mf)['segments'].tolist()]
        self.mem = RB.BlockMemory(hold_s=float(gp('route_block_mem_s')))
        self.mon = RB.BlockMonitor(float(gp('route_block_persist_s')), int(gp('route_block_min_scans')), float(gp('route_block_static_m')))
        self.movers = []            # (t, x, y) odom
        self.new_scan = False
        self.used = set()
        self.cool_until = 0.0
        self.grid_tries = {}
        self.state = 'clear'
        self.last_fix_xy = None
        self.odo_m = 0.0            # distance driven (estimate), for the stop-error estimate
        self.odo_fix_m = None       # odo_m at the last /checkpoint_correction
        self._last_xy = None
        self.finish_idx = None
        self.finish_stop = None
        self.return_planned = False
        if self.zone is not None:
            for w in self.zone.via:
                if RB.reserved_words(w[2]):
                    raise ValueError(f'finish via waypoint "{w[2]}" contains a reserved word {RB.RESERVED}')
            node.waypoints.extend(self.zone.via)
            node.waypoints.append((self.zone.target[0], self.zone.target[1], FZ.FINISH_NAME))
            self.finish_stop = FZ.FinishStop(self.zone, float(gp('finish_slow_radius_m')), float(gp('finish_stop_tol_m')),
                                             float(gp('finish_margin_m')), float(gp('finish_timeout_s')))
            node.get_logger().info(f'FINISH zone {[(round(x, 2), round(y, 2)) for x, y in self.zone.corners]}, target {self.zone.target}, '
                                   f'{len(self.zone.via)} return waypoints' + ('' if self.zone.via else ' (grid route at the start of the return leg)'))
        if self.alternates:
            node.get_logger().info(f'ROUTE alternates: {self.alternates}; block check {"ON" if self.block_on else "OFF"}')
        if self.block_on or self.zone is not None:
            node.create_subscription(ObstacleList, '/obstacle_list', self._obs_cb, 10)
            node.create_subscription(ObstacleList, '/dynamic_obstacles', self._dyn_cb, 10)
            try:
                from igvc_msgs.msg import CheckpointCorrection
                node.create_subscription(CheckpointCorrection, '/checkpoint_correction', self._fix_cb, 10)
            except ImportError:
                pass

    # ------------------------------------------------------------ inputs
    def _now(self):
        return self.n.get_clock().now().nanoseconds * 1e-9

    def _lidar_x(self):
        try:
            return float(self.gp('lidar_x'))
        except Exception:
            return 0.28

    def _obs_cb(self, msg):
        if self.n.current_pose is None:
            return
        t = self._now()
        circ = lidar_to_world(self.n._rover_xyyaw(), [(float(o.x), float(o.y), float(o.radius)) for o in msg.obstacles], self._lidar_x(), 0.05, 0.05, 1.0)
        mv = [(x, y) for tt, x, y in self.movers if t - tt <= 1.0]
        self.mem.add(t, RB.exclude_movers(circ, mv, float(self.gp('route_block_mover_excl_m'))))
        self.new_scan = True

    def _dyn_cb(self, msg):
        if self.n.current_pose is None:
            return
        t = self._now()
        pts = lidar_to_world(self.n._rover_xyyaw(), [(float(o.x), float(o.y), float(o.radius)) for o in msg.obstacles], self._lidar_x(), 0.0, 0.0, 1.0)
        self.movers = [m for m in self.movers if t - m[0] <= 1.0] + [(t, x, y) for x, y, _ in pts]

    def _fix_cb(self, msg):
        self.last_fix_xy = (float(msg.x), float(msg.y))
        self.odo_fix_m = self.odo_m

    # ------------------------------------------------------------ hook
    def navigate_tick(self, now_s, rx, ry):
        n = self.n
        if self._last_xy is not None:
            self.odo_m += math.hypot(rx - self._last_xy[0], ry - self._last_xy[1])
        self._last_xy = (rx, ry)
        idx = n.current_waypoint_idx
        if self.zone is not None and idx == len(n.waypoints) - 1 and n.waypoints[idx][2] == FZ.FINISH_NAME:
            return self._finish_tick(now_s, rx, ry)
        if self.block_on:
            return self._block_tick(now_s, rx, ry)
        return False

    def _set_cap(self, name, v):
        if name not in self.n._caps and v <= 0.0:
            return
        self.n._set_cap(name, v)

    def _replace_route(self, new_wps, why):
        n = self.n
        n.waypoints[:] = new_wps
        n._wp_orig.clear()              # keyed by index: the indices moved
        n._wp_stuck.reset()
        n._near_t0 = None
        self.mon.reset()
        self.state = 'clear'
        self._set_cap('block', 0.0)
        self.cool_until = self._now() + float(self.gp('route_block_cooldown_s'))
        n.get_logger().warn(why)
        n.publish_waypoint()

    def _block_tick(self, now_s, rx, ry):
        n = self.n
        idx = n.current_waypoint_idx
        desc = str(n.waypoints[idx][2])
        if now_s < self.cool_until or any(k in desc for k in SKIP_BLOCK):
            return False
        poly = RB.corridor_polyline((rx, ry), n.waypoints, idx, prev_xy=None if idx > 0 else (rx, ry),
                                    lookahead_m=float(self.gp('route_block_lookahead_m')))
        res = RB.corridor_check(poly, self.mem.circles(now_s), float(self.gp('route_block_corridor_half_m')))
        st = self.mon.update(now_s, res, self.new_scan)
        self.new_scan = False
        if st != self.state:
            if st == 'suspect':
                n.get_logger().info(f'route block SUSPECTED on the leg to [{idx}] "{desc}": barrier {res and res.get("barrier")}, '
                                    f'reach {res and round(res["reach_s"], 2)} of {res and round(res["length"], 2)} m')
            elif st == 'clear':
                n.get_logger().info(f'route block cleared on the leg to [{idx}] "{desc}" (gap found)')
            self.state = st
        if st == 'suspect':
            self._set_cap('block', float(self.gp('route_block_suspect_speed_mps')))
            return False
        if st == 'clear':
            self._set_cap('block', 0.0)
            return False
        # confirmed
        bx = self.mon.xy0
        n.get_logger().warn(f'ROUTE BLOCKED: leg to [{idx}] "{desc}", barrier at {bx and (round(bx[0], 2), round(bx[1], 2))}, '
                            f'{self.mon.scans} scans over {now_s - self.mon.since:.1f} s, no gap >= {2 * (RB.HALF_W + RB.MARGIN):.3f} m in the '
                            f'{2 * float(self.gp("route_block_corridor_half_m")):.2f} m corridor')
        alt = RB.select_branch(n.waypoints, idx, self.alternates, (rx, ry), self.used)
        if alt is not None:
            self.used.add(alt.name)
            new = RB.splice_branch(n.waypoints, idx, alt)
            self._replace_route(new, f'ALTERNATE "{alt.name}" selected: replaces {alt.replaces}, {len(alt.waypoints)} branch waypoints, '
                                     f'rejoins at "{alt.rejoin}"')
            return True
        if bool(self.gp('route_block_grid_fallback')) and self.grid_tries.get(desc, 0) < 2:
            self.grid_tries[desc] = self.grid_tries.get(desc, 0) + 1
            goal = n.waypoints[idx][:2]
            route = RB.grid_route((rx, ry), goal, self.mem.circles(now_s), self.map_segs, max_half_m=float(self.gp('route_block_grid_max_half_m')))
            if route:
                ins = [(x, y, f'Grid detour {k + 1}') for k, (x, y) in enumerate(route[:-1])]
                self._replace_route(list(n.waypoints[:idx]) + ins + list(n.waypoints[idx:]),
                                    f'GRID FALLBACK: no alternate in the route for "{desc}": {len(ins)} detour waypoints over the memory '
                                    f'+ {len(self.map_segs)} map walls: {[(round(x, 1), round(y, 1)) for x, y, _ in ins]}')
                return True
            n.get_logger().error(f'GRID FALLBACK: no free route to "{desc}" inside the grid: holding the route (planner recoveries only)')
        self.mon.reset()
        self.state = 'clear'
        self._set_cap('block', 0.0)
        self.cool_until = now_s + float(self.gp('route_block_cooldown_s'))
        return False

    def _finish_tick(self, now_s, rx, ry):
        n = self.n
        idx = n.current_waypoint_idx
        if not self.return_planned:
            self.return_planned = True
            if not self.zone.via and math.hypot(self.zone.target[0] - rx, self.zone.target[1] - ry) > 3.0:
                route = RB.grid_route((rx, ry), self.zone.target, self.mem.circles(now_s), self.map_segs,
                                      max_half_m=float(self.gp('route_block_grid_max_half_m')))
                if route and len(route) > 1:
                    ins = [(x, y, f'Return grid {k + 1}') for k, (x, y) in enumerate(route[:-1])]
                    n.waypoints[idx:idx] = ins
                    n._wp_orig.clear()
                    n.get_logger().info(f'FINISH return leg: grid route over the memory + {len(self.map_segs)} map walls, {len(ins)} waypoints')
                    n.publish_waypoint()
                    return True
                n.get_logger().info('FINISH return leg: no grid route (or no map): straight to the finish target, planner avoidance only')
        dec, info = self.finish_stop.update(now_s, (rx, ry, n._pose_yaw()))
        if dec == 'slow':
            self._set_cap('finish', float(self.gp('finish_speed_mps')))
        elif dec == 'drive':
            self._set_cap('finish', 0.0)
        if dec in ('stop', 'stop_outside'):
            n.cmd_pub.publish(Twist())
            self._set_cap('finish', 0.0)
            self._set_cap('block', 0.0)
            ref = self.odo_fix_m
            since = self.odo_m - (ref if ref is not None else 0.0)
            est = FZ.expected_stop_error(since, float(self.gp('finish_drift_frac')), stop_tol_m=float(self.gp('finish_stop_tol_m')))
            msg = (f'FINISH {"STOPPED INSIDE" if dec == "stop" else "STOPPED OUTSIDE (timeout)"}: pose ({rx:.2f}, {ry:.2f}, '
                   f'{math.degrees(n._pose_yaw()):.0f} deg), target dist {info["dist"]:.2f} m, footprint margin {info["foot_margin"]:.2f} m (estimate); '
                   f'expected stop error ~{est:.2f} m ({f"no LiDAR fix this run: {since:.1f} m of flow + IMU dead reckoning" if ref is None else f"{since:.1f} m driven since the last LiDAR fix"})')
            (n.get_logger().info if dec == 'stop' else n.get_logger().error)(msg)
            n._advance()
            return True
        return True


def load_route_data(path):
    """The whole route YAML as a dict ({} for '' / None)."""
    if not path:
        return {}
    import os
    import yaml
    with open(os.path.expanduser(str(path))) as f:
        return yaml.safe_load(f) or {}
