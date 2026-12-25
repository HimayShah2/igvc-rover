"""Arm position in the camera image (pure functions, no ROS): forward kinematics of the arm from the measured joint angles (4 joint slots; the real arm is 3-DOF, its wrist slot is the fixed gripper angle),
pinhole projection into the chassis camera, the image-plane mask of the arm links, and a visibility prediction for a point or
the payload (visible / hidden by the arm / outside the image). Used by camera_node (arm mask) and task_state_machine_node
(occlusion versus gone). Geometry defaults come from src/igvc_description/config/robot_geometry.yaml (same numbers as rover.urdf.xacro
and arm_ik_solver_node)."""
import math

try:
    from igvc_description.geometry import geo
except ImportError:  # geometry yaml package not installed: keep the built-in defaults
    def geo(name, default, logger=None):
        return default

ARM_BASE = (geo('arm_base_x', 0.275), 0.0, geo('arm_base_z', 0.35))       # arm_base_link in base_link
ARM_LINKS = (geo('arm_upper_arm_length', 0.15), geo('arm_forearm_length', 0.14), geo('arm_wrist_to_grasp', 0.08))
ARM_H0 = round(geo('arm_waist_z', 0.04) + geo('arm_shoulder_z', 0.08), 9)  # shoulder above arm_base_link (0.12)


def arm_points_base(joint_positions, arm_base=ARM_BASE, links=ARM_LINKS, h0=ARM_H0):
    """Forward kinematics of the arm (4 joint slots, see the module docstring), points in base_link: arm base, shoulder, elbow, wrist, grasp centre.
    Same convention as arm_ik_solver_node: q2 = upper-arm elevation, q2+q3 = forearm elevation, q2+q3+q4 = gripper elevation; q1 = yaw."""
    q1, q2, q3, q4 = [float(q) for q in joint_positions]
    l1, l2, l3 = links
    planar = [(0.0, 0.0)]                                    # (radius from the waist axis, height above arm_base_link)
    planar.append((0.0, h0))
    planar.append((planar[-1][0] + l1 * math.cos(q2), planar[-1][1] + l1 * math.sin(q2)))
    planar.append((planar[-1][0] + l2 * math.cos(q2 + q3), planar[-1][1] + l2 * math.sin(q2 + q3)))
    planar.append((planar[-1][0] + l3 * math.cos(q2 + q3 + q4), planar[-1][1] + l3 * math.sin(q2 + q3 + q4)))
    return [(arm_base[0] + r * math.cos(q1), arm_base[1] + r * math.sin(q1), arm_base[2] + z) for r, z in planar]


def project_base_point(pt, cam):
    """Pinhole projection of a base_link point. cam: fx, cx, cy, cam_pos (x, y, z), pitch (nose-down, rad). Returns (u, v, depth)."""
    cp, sp = math.cos(cam['pitch']), math.sin(cam['pitch'])
    rx, ry, rz = [pt[i] - cam['cam_pos'][i] for i in range(3)]
    yaw = cam.get('yaw', 0.0)                                # camera yaw in base_link (+ = left): rotate into the camera heading
    if yaw:
        rx, ry = math.cos(yaw) * rx + math.sin(yaw) * ry, -math.sin(yaw) * rx + math.cos(yaw) * ry
    depth = rx * cp - rz * sp
    left = ry
    up = rx * sp + rz * cp
    if depth < 0.02:
        return None
    return cam['cx'] - cam['fx'] * left / depth, cam['cy'] - cam['fx'] * up / depth, depth


def _clip_near(p0, p1, cam, near=0.05):
    """Clip the 3D segment p0-p1 (base_link) to the camera depth >= near. Returns the (possibly shortened) end points or None."""
    cp, sp = math.cos(cam['pitch']), math.sin(cam['pitch'])

    def depth(p):
        return (p[0] - cam['cam_pos'][0]) * cp - (p[2] - cam['cam_pos'][2]) * sp
    d0, d1 = depth(p0), depth(p1)
    if d0 < near and d1 < near:
        return None
    if d0 >= near and d1 >= near:
        return p0, p1
    t = (near - d0) / (d1 - d0)
    cut = tuple(p0[i] + t * (p1[i] - p0[i]) for i in range(3))
    return (cut, p1) if d0 < near else (p0, cut)


def arm_mask_polygon(joint_positions, cam_params):
    """Image-plane polygons (lists of (x, y)) covering the arm links, each link a segment grown by cam_params['pad_px'] on every side.
    cam_params: fx, cx, cy, cam_pos, pitch, pad_px; optional arm_base, links, h0. A link that starts behind the camera is clipped
    at 5 cm depth (it still covers the top of the image); a link wholly behind the camera is skipped."""
    pts = arm_points_base(joint_positions, cam_params.get('arm_base', ARM_BASE),
                          cam_params.get('links', ARM_LINKS), cam_params.get('h0', ARM_H0))
    pad = float(cam_params.get('pad_px', 15))
    polys = []
    for p0, p1 in zip(pts[:-1], pts[1:]):
        seg = _clip_near(p0, p1, cam_params)
        if seg is None:
            continue
        a, b = project_base_point(seg[0], cam_params), project_base_point(seg[1], cam_params)
        if a is None or b is None:
            continue
        (x0, y0), (x1, y1) = a[:2], b[:2]
        dx, dy = x1 - x0, y1 - y0
        n = math.hypot(dx, dy)
        ux, uy = (dx / n, dy / n) if n > 1e-6 else (1.0, 0.0)
        ex, ey = ux * pad, uy * pad                          # extend past both ends
        nx, ny = -uy * pad, ux * pad                         # sideways
        polys.append([(x0 - ex + nx, y0 - ey + ny), (x1 + ex + nx, y1 + ey + ny),
                      (x1 + ex - nx, y1 + ey - ny), (x0 - ex - nx, y0 - ey - ny)])
    return polys


def _hull(points):
    """Convex hull (monotone chain) of 2D points, counter-clockwise, no repeated end point."""
    pts = sorted(set(points))
    if len(pts) < 3:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, up = [], []
    for p in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(up) >= 2 and cross(up[-2], up[-1], p) <= 0:
            up.pop()
        up.append(p)
    return lo[:-1] + up[:-1]


def box_polygon(cam, x0, x1, y0, y1, z0, z1, limit=20000.0):
    """Image polygon (convex hull) of the base_link box [x0,x1] x [y0,y1] x [z0,z1] seen by the camera. Edges are clipped at the
    camera near plane first; None when the box is wholly behind the camera. Coordinates are clamped to +-limit px (cv2.fillPoly range)."""
    c = [(x, y, z) for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)]
    edges = [(a, b) for i, a in enumerate(c) for b in c[i + 1:] if sum(a[k] != b[k] for k in range(3)) == 1]
    pts = []
    for a, b in edges:
        seg = _clip_near(a, b, cam)
        if seg is None:
            continue
        for q in seg:
            r = project_base_point(q, cam)
            if r is not None:
                pts.append((max(-limit, min(limit, r[0])), max(-limit, min(limit, r[1]))))
    return _hull(pts) if len(pts) >= 3 else None


class DeckLoad:
    """Payloads set down on the rover's own deck, latched from /arm_feedback alone: the gripper OPENS (after being closed) with the grasp centre
    over the deck and low above it. From then on that object is part of the rover body for the camera (box_polygon of each entry of .boxes,
    base_link (x0, x1, y0, y1, z0, z1)). With a fitted grip current sensor a gripper that closed on nothing adds no box."""

    PAD_M = 0.01          # box grown by this much: placing error. The detector removes only what the image really shows inside it.

    def __init__(self, chassis_length, chassis_width, radius, height, arm_base=ARM_BASE, grip_min_a=0.3):
        self.hl, self.hw = 0.5 * chassis_length, 0.5 * chassis_width
        self.radius, self.height, self.arm_base, self.grip_min_a = float(radius), float(height), tuple(arm_base), float(grip_min_a)
        self.boxes = []
        self._closed, self._carried = False, False

    def update(self, joints, closed, grip_a=None, current_valid=False, contact=False):
        """One /arm_feedback sample. True when a box was added. An object counts as carried when, at any time during the closure, the current
        or the contact flag showed one (the squeeze is relieved afterwards); without a current sensor every closure counts."""
        closed = bool(closed)
        opened = self._closed and not closed
        self._closed = closed
        if closed:
            self._carried = self._carried or contact or not current_valid or grip_a is None or not grip_a < self.grip_min_a
            return False
        carried, self._carried = self._carried, False
        if not (opened and carried):
            return False
        x, y, z = arm_points_base(joints, self.arm_base)[-1]
        if abs(x) > self.hl or abs(y) > self.hw or z - self.arm_base[2] > self.height + 0.08:
            return False                     # opened away from the deck (at a pedestal, on the way there)
        r, z0 = self.radius, self.arm_base[2]
        if any(abs(0.5 * (b[0] + b[1]) - x) < r and abs(0.5 * (b[2] + b[3]) - y) < r for b in self.boxes):
            return False
        h = r + self.PAD_M
        self.boxes.append((x - h, x + h, y - h, y + h, z0, z0 + self.height + 0.01))
        return True


def body_self_polygons(cam, chassis_length, chassis_width, deck_z, rim=None):
    """Image polygons of the rover's own static body parts that the camera sees: the deck box (ground to the deck top, the front edge
    and the top face) and, with rim = dict(height, front_height, thickness, x_min, x_max, y_inner), the three rim walls of each side
    (outer, rear, front; same boxes as the rim_side macro in rover.urdf.xacro). Static: compute once per image size.
    cam: fx, cx, cy, cam_pos, pitch (optional yaw)."""
    hl, hw = 0.5 * chassis_length, 0.5 * chassis_width
    boxes = [(-hl, hl, -hw, hw, 0.0, deck_z)]
    if rim:
        t, h, hf = rim['thickness'], rim['height'], rim['front_height']
        x0, x1, yi = rim['x_min'], rim['x_max'], rim['y_inner']
        for s in (1.0, -1.0):
            ya, yb = sorted((s * yi, s * hw))
            yo = sorted((s * (hw - t), s * hw))
            boxes.append((x0, x1, yo[0], yo[1], deck_z, deck_z + h))                  # outer wall along the deck edge
            boxes.append((x0, x0 + t, ya, yb, deck_z, deck_z + h))                    # rear wall
            boxes.append((x1 - t, x1, ya, yb, deck_z, deck_z + hf))                   # front wall (low lip)
    return [pl for pl in (box_polygon(cam, *b) for b in boxes) if pl]


def point_in_polygon(x, y, poly):
    inside = False
    j = len(poly) - 1
    for i in range(len(poly)):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi) + xi:
            inside = not inside
        j = i
    return inside


def rect_touches_polys(rect, polys, margin_px=0.0):
    """True when the pixel rectangle (x, y, w, h), grown by margin_px, overlaps any polygon (list of (x, y)). Exact for convex polygons."""
    x, y, w, h = rect
    x0, y0, x1, y1 = x - margin_px, y - margin_px, x + w + margin_px, y + h + margin_px
    corners = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
    for poly in polys:
        if any(x0 <= px <= x1 and y0 <= py <= y1 for px, py in poly):
            return True
        if any(point_in_polygon(cx, cy, poly) for cx, cy in corners):
            return True
        for i in range(len(poly)):
            a, b = poly[i], poly[(i + 1) % len(poly)]
            for j in range(4):
                if _segments_cross(a, b, corners[j], corners[(j + 1) % 4]):
                    return True
    return False


def _segments_cross(p1, p2, p3, p4):
    def orient(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    d1, d2 = orient(p3, p4, p1), orient(p3, p4, p2)
    d3, d4 = orient(p1, p2, p3), orient(p1, p2, p4)
    return ((d1 > 0) != (d2 > 0)) and ((d3 > 0) != (d4 > 0))


def payload_visibility(centre_xy_base, joint_positions, cam, img_w, img_h, base_z, height_m, radius_m, hidden_frac=0.3, edge_px=4):
    """Predict what the camera can see of the payload (a vertical cylinder standing on a surface at height base_z in base_link).
    centre_xy_base: axis position (x, y) in base_link. cam: see arm_mask_polygon. Samples 5 points up the axis on the camera-facing
    side. Returns (state, hidden_fraction, in_image_fraction); state is
      'out_of_view'  fewer than half of the sample points project into the image (or lie behind / too close to the camera),
      'occluded'     at least hidden_frac of the in-image points lie inside the predicted arm mask,
      'visible'      otherwise."""
    cx, cy = centre_xy_base
    n = 5
    inside = hidden = 0
    for k in range(n):
        z = base_z + height_m * (0.1 + 0.8 * k / (n - 1))
        # point on the cylinder skin that faces the camera
        dx, dy = cam['cam_pos'][0] - cx, cam['cam_pos'][1] - cy
        d = math.hypot(dx, dy)
        px, py = (cx + radius_m * dx / d, cy + radius_m * dy / d) if d > 1e-6 else (cx, cy)
        pr = project_base_point((px, py, z), cam)
        if pr is None:
            continue
        u, v = pr[0], pr[1]
        if edge_px <= u <= img_w - edge_px and edge_px <= v <= img_h - edge_px:
            inside += 1
            if joint_positions is not None and any(point_in_polygon(u, v, pl) for pl in arm_mask_polygon(joint_positions, cam)):
                hidden += 1
    frac_in = inside / n
    if frac_in < 0.5:
        return 'out_of_view', 0.0, frac_in
    frac_hidden = hidden / inside
    return ('occluded' if frac_hidden >= hidden_frac else 'visible'), frac_hidden, frac_in
