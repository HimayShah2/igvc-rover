"""Configurable 5-ultrasonic-sensor geometry and short-horizon obstacle memory (pure Python, no ROS)."""
import math
import numpy as np

ULTRASONIC_NAMES = ('fl', 'fr', 'rl', 'rr', 'rear')


def compute_sensor_poses(
    chassis_length: float,
    chassis_width: float,
    corner_inset_x: float,
    corner_inset_y: float,
    rear_inset_x: float,
    yaws: dict,
):
    """Return {name: (x, y, yaw)} in base_link for 4 inset top-plate corners + 1 rear-center sensor."""
    x_abs = max(0.0, 0.5 * float(chassis_length) - float(corner_inset_x))
    y_abs = max(0.0, 0.5 * float(chassis_width) - float(corner_inset_y))
    rear_x = -(max(0.0, 0.5 * float(chassis_length) - float(rear_inset_x)))
    return {
        'fl': (x_abs, y_abs, float(yaws['fl'])),
        'fr': (x_abs, -y_abs, float(yaws['fr'])),
        'rl': (-x_abs, y_abs, float(yaws['rl'])),
        'rr': (-x_abs, -y_abs, float(yaws['rr'])),
        'rear': (rear_x, 0.0, float(yaws['rear'])),
    }


def range_to_base_point(range_m: float, sensor_pose, min_range: float, max_use_m: float):
    """Project one valid ultrasonic range along its sensor axis into base_link (bx, by), or None."""
    if not math.isfinite(range_m) or range_m < float(min_range) or range_m > float(max_use_m):
        return None
    sx, sy, syaw = sensor_pose
    return sx + float(range_m) * math.cos(syaw), sy + float(range_m) * math.sin(syaw)


class UltrasonicMemory:
    """Short-lived world-frame point memory for the 5 ultrasonic sensors.

    Clears points inside a sensor's current cone when a newer reading shows clear space past them,
    ignores points inside traversable_zones (ramps) or deep inside the chassis footprint, and expires
    points after `mem_s` seconds.
    """

    def __init__(self, cell_size: float = 0.06):
        self.cell = float(cell_size)
        self.mem = {}  # (ix, iy) -> (wx, wy, t_last, sensor_name)

    def clear(self):
        self.mem.clear()

    def shift(self, dx: float, dy: float):
        if not self.mem:
            return
        shifted = {}
        for wx, wy, t_last, src in self.mem.values():
            nx, ny = wx + dx, wy + dy
            shifted[(int(nx // self.cell), int(ny // self.cell))] = (nx, ny, t_last, src)
        self.mem = shifted

    def update_reading(
        self,
        name: str,
        range_m: float,
        sensor_pose,
        rover_pose,
        now: float,
        min_range: float,
        max_use_m: float,
        fov: float,
        clear_margin_m: float,
        traversable_zones,
        half_l: float,
        half_w: float,
        inside_shrink_m: float,
    ):
        rx, ry, yaw = rover_pose
        c, s = math.cos(yaw), math.sin(yaw)
        sx, sy, syaw = sensor_pose
        # Sensor position and axis in world frame
        swx = rx + c * sx - s * sy
        swy = ry + s * sx + c * sy
        swyaw = yaw + syaw
        clear_r = min(float(range_m), float(max_use_m)) if (math.isfinite(range_m) and range_m >= float(min_range)) else float(max_use_m)
        half_fov = 0.5 * float(fov)

        if self.mem:
            drop_keys = []
            for key, (wx, wy, _, src) in self.mem.items():
                dx, dy = wx - swx, wy - swy
                dist = math.hypot(dx, dy)
                ang = math.atan2(math.sin(math.atan2(dy, dx) - swyaw), math.cos(math.atan2(dy, dx) - swyaw))
                if abs(ang) <= half_fov and dist < clear_r - float(clear_margin_m):
                    drop_keys.append(key)
                elif src == name and dist < clear_r - float(clear_margin_m):
                    drop_keys.append(key)
            for k in drop_keys:
                del self.mem[k]

        pt = range_to_base_point(range_m, sensor_pose, min_range, max_use_m)
        if pt is None:
            return
        bx, by = pt
        if abs(bx) < float(half_l) - float(inside_shrink_m) and abs(by) < float(half_w) - float(inside_shrink_m):
            return
        wx = rx + c * bx - s * by
        wy = ry + s * bx + c * by
        for z in traversable_zones or ():
            if z[0] <= wx <= z[2] and z[1] <= wy <= z[3]:
                return
        key = (int(wx // self.cell), int(wy // self.cell))
        self.mem[key] = (float(wx), float(wy), float(now), name)

    def query_base(
        self,
        rx: float,
        ry: float,
        yaw: float,
        now: float,
        mem_s: float,
        radius_m: float,
        half_l: float,
        half_w: float,
        inside_shrink_m: float,
        max_dist: float = 3.5,
    ):
        if not self.mem:
            return np.zeros((0, 3))
        drop = [k for k, (_, _, t, _) in self.mem.items() if (now - t) > float(mem_s)]
        for k in drop:
            del self.mem[k]
        if not self.mem:
            return np.zeros((0, 3))
        c, s = math.cos(yaw), math.sin(yaw)
        pts = []
        keep = {}
        for k, (wx, wy, t, src) in self.mem.items():
            dx, dy = wx - rx, wy - ry
            bx = dx * c + dy * s
            by = -dx * s + dy * c
            if abs(bx) < float(half_l) - float(inside_shrink_m) and abs(by) < float(half_w) - float(inside_shrink_m):
                continue
            keep[k] = (wx, wy, t, src)
            if math.hypot(bx, by) < float(max_dist):
                pts.append((bx, by, float(radius_m)))
        self.mem = keep
        return np.array(pts, dtype=float) if pts else np.zeros((0, 3))
