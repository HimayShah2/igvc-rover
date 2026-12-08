"""Qt widgets of the view tabs (QPainter only: pyqtgraph is not installed). Data comes from a `hub` object (see igvc_tuner_gui.Hub)."""
import math
import time

import numpy as np
from PyQt5 import QtCore, QtGui, QtWidgets

import tuner_views as V


class _Zoom(QtWidgets.QWidget):
    """Base: world <-> screen transform with wheel zoom and drag pan. World: x forward / y left (REP 103) or odom x / y."""

    def __init__(self, scale=60.0):
        super().__init__()
        self.scale = scale
        self.center = [0.0, 0.0]          # world point at the widget centre
        self.setMinimumSize(520, 420)
        self._drag = None
        self.setMouseTracking(True)

    # world -> screen. Odom view: x right, y up. LiDAR view overrides rotate=True: x up, y left.
    rotate = False

    def w2s(self, x, y):
        dx, dy = x - self.center[0], y - self.center[1]
        if self.rotate:
            return QtCore.QPointF(self.width() / 2 - dy * self.scale, self.height() / 2 - dx * self.scale)
        return QtCore.QPointF(self.width() / 2 + dx * self.scale, self.height() / 2 - dy * self.scale)

    def wheelEvent(self, ev):
        f = 1.15 if ev.angleDelta().y() > 0 else 1 / 1.15
        self.scale = max(2.0, min(800.0, self.scale * f))
        self.update()

    def mousePressEvent(self, ev):
        self._drag = (ev.pos(), list(self.center))

    def mouseMoveEvent(self, ev):
        if self._drag is not None:
            d = ev.pos() - self._drag[0]
            if self.rotate:
                self.center = [self._drag[1][0] + d.y() / self.scale, self._drag[1][1] + d.x() / self.scale]
            else:
                self.center = [self._drag[1][0] - d.x() / self.scale, self._drag[1][1] + d.y() / self.scale]
            self.update()

    def mouseReleaseEvent(self, ev):
        self._drag = None

    def _poly(self, p, pts, closed=False):
        qp = QtGui.QPolygonF([self.w2s(x, y) for x, y in pts])
        if closed:
            p.drawPolygon(qp)
        else:
            p.drawPolyline(qp)

    def _footprint(self, p, pose, fl, fw, color='#1565c0'):
        x, y, yaw = pose
        c, s = math.cos(yaw), math.sin(yaw)
        pts = [(x + c * a - s * b, y + s * a + c * b) for a, b in ((fl / 2, fw / 2), (fl / 2, -fw / 2), (-fl / 2, -fw / 2), (-fl / 2, fw / 2))]
        p.setPen(QtGui.QPen(QtGui.QColor(color), 2))
        p.setBrush(QtGui.QColor(21, 101, 192, 40))
        self._poly(p, pts, True)
        p.drawLine(self.w2s(x, y), self.w2s(x + c * fl / 2, y + s * fl / 2))


class LidarView(_Zoom):
    rotate = True

    def __init__(self, hub):
        super().__init__(scale=55.0)
        self.hub = hub

    def paintEvent(self, ev):
        h = self.hub
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        p.fillRect(self.rect(), QtGui.QColor('#10151a'))
        # range rings
        p.setPen(QtGui.QPen(QtGui.QColor('#33414d'), 1))
        o = self.w2s(0, 0)
        maxr = 10
        for r in V.range_rings(maxr, 1.0):
            p.setPen(QtGui.QPen(QtGui.QColor('#33414d'), 1))
            p.drawEllipse(o, r * self.scale, r * self.scale)
            p.setPen(QtGui.QColor('#6b7f8e'))
            p.drawText(self.w2s(r, 0) + QtCore.QPointF(4, -2), '%d m' % r)
        p.setPen(QtGui.QPen(QtGui.QColor('#33414d'), 1))
        p.drawLine(self.w2s(-maxr, 0), self.w2s(maxr, 0))
        p.drawLine(self.w2s(0, -maxr), self.w2s(0, maxr))
        scan = h.last('/scan')
        info = 'no /scan yet'
        if scan is not None:
            lx = h.lidar_x
            # visible sector (from the real message: first and last angle)
            a0, a1 = scan.angle_min, scan.angle_max
            for a in (a0, a1):
                p.setPen(QtGui.QPen(QtGui.QColor('#8a6d1d'), 1, QtCore.Qt.DashLine))
                p.drawLine(self.w2s(lx, 0), self.w2s(lx + maxr * math.cos(a), maxr * math.sin(a)))
            pts = V.scan_to_base_points(scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max, lx)
            p.setPen(QtGui.QPen(QtGui.QColor('#4fc3f7'), 3))
            for x, y in pts:
                p.drawPoint(self.w2s(x, y))
            info = '/scan: %d valid of %d rays, sector %.0f to %.0f deg' % (len(pts), len(scan.ranges), math.degrees(a0), math.degrees(a1))
        # obstacles
        obs = h.last('/obstacle_list')
        if obs is not None:
            c = V.lidar_circles_to_base([(o_.x, o_.y, o_.radius) for o_ in obs.obstacles], h.lidar_x)
            p.setBrush(QtCore.Qt.NoBrush)
            p.setPen(QtGui.QPen(QtGui.QColor('#ffa726'), 2))
            for x, y, r in c:
                p.drawEllipse(self.w2s(x, y), max(r, 0.03) * self.scale, max(r, 0.03) * self.scale)
        dyn = h.last('/dynamic_obstacles')
        if dyn is not None and h.age('/dynamic_obstacles') < 3.0:
            c = V.lidar_circles_to_base([(o_.x, o_.y, o_.radius) for o_ in dyn.obstacles], h.lidar_x)
            vel = h.dyn_vel
            for i, (x, y, r) in enumerate(c):
                p.setPen(QtGui.QPen(QtGui.QColor('#ef5350'), 3))
                p.drawEllipse(self.w2s(x, y), max(r, 0.03) * self.scale, max(r, 0.03) * self.scale)
                if i < len(vel) and vel[i] is not None:
                    vx, vy = vel[i]                     # base frame m/s
                    q0, q1 = self.w2s(x, y), self.w2s(x + vx, y + vy)
                    p.drawLine(q0, q1)
                    p.drawText(q1 + QtCore.QPointF(5, 0), '%.2f m/s' % math.hypot(vx, vy))
        # ultrasonic sensors: pose from robot_geometry.yaml, cone = fov, filled length = the range read on /ultrasonic/<name>
        us_txt = []
        fov = h.geo.get('ultrasonic_fov', 0.5236)
        rmax = h.geo.get('ultrasonic_max_range', 2.5)
        for name, pose, rng, age_ in h.ultrasonic():
            fresh = rng is not None and age_ < 2.0
            hit = fresh and math.isfinite(rng)
            full = V.ultrasonic_cone(pose, fov, rmax)
            p.setPen(QtGui.QPen(QtGui.QColor('#6a1b9a' if fresh else '#4a4a4a'), 1, QtCore.Qt.DashLine))
            p.setBrush(QtCore.Qt.NoBrush)
            self._poly(p, full, True)
            if hit:
                p.setPen(QtGui.QPen(QtGui.QColor('#ce93d8'), 1))
                p.setBrush(QtGui.QColor(206, 147, 216, 70))
                self._poly(p, V.ultrasonic_cone(pose, fov, min(rng, rmax)), True)
            p.setBrush(QtGui.QColor('#ce93d8'))
            p.setPen(QtGui.QPen(QtGui.QColor('#ce93d8'), 1))
            p.drawEllipse(self.w2s(pose[0], pose[1]), 3, 3)
            us_txt.append('%s %s' % (name, ('%.2f m' % rng) if hit else ('inf' if fresh else '-')))
        # footprint
        fl, fw = h.footprint
        p.setPen(QtGui.QPen(QtGui.QColor('#66bb6a'), 2))
        p.setBrush(QtCore.Qt.NoBrush)
        self._poly(p, [(fl / 2, fw / 2), (fl / 2, -fw / 2), (-fl / 2, -fw / 2), (-fl / 2, fw / 2)], True)
        p.setBrush(QtGui.QColor('#66bb6a'))
        p.drawEllipse(self.w2s(0, 0), 3, 3)
        p.setPen(QtGui.QColor('#cfd8dc'))
        p.drawText(8, 16, 'LiDAR, base_link frame (front = up, left = left). Footprint %.3f x %.3f m, lidar_x %.3f m' % (fl, fw, h.lidar_x))
        p.drawText(8, 32, info)
        p.drawText(8, 48, 'ultrasonic (violet cone = sensor field of view, filled = range read): ' + '   '.join(us_txt))
        nobs = len(obs.obstacles) if obs is not None else 0
        nd = len(dyn.obstacles) if dyn is not None else 0
        p.drawText(8, self.height() - 8, 'orange = /obstacle_list (%d)   red = /dynamic_obstacles (%d, arrow = velocity estimated from successive messages)   wheel: zoom, drag: pan' % (nobs, nd))
        p.end()


class MapView(_Zoom):
    def __init__(self, hub):
        super().__init__(scale=25.0)
        self.hub = hub
        self.follow = True
        self._img_key = None
        self._qimg = None

    def show_map_area(self):
        m = self.hub.last('/map')
        if m is not None:
            self.follow = False
            r = m.info.resolution
            self.center = [m.info.origin.position.x + m.info.width * r / 2, m.info.origin.position.y + m.info.height * r / 2]
            self.scale = max(2.0, min(self.width(), self.height()) / max(m.info.width * r, 1.0) * 0.9)
            self.update()

    def paintEvent(self, ev):
        h = self.hub
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        p.fillRect(self.rect(), QtGui.QColor('#f4f4f4'))
        pose = h.pose()
        if self.follow and pose is not None:
            self.center = [pose[0], pose[1]]
        m = h.last('/map')
        info = ['/map: none yet']
        if m is not None:
            key = (m.header.stamp.sec, m.header.stamp.nanosec, m.info.width, m.info.height)
            if key != self._img_key:
                rgb = V.occupancy_to_rgb(m.info.width, m.info.height, np.asarray(m.data))
                self._qimg = QtGui.QImage(rgb.data, rgb.shape[1], rgb.shape[0], rgb.shape[1] * 3, QtGui.QImage.Format_RGB888).copy()
                self._img_key = key
            res = m.info.resolution
            tl = self.w2s(m.info.origin.position.x, m.info.origin.position.y + m.info.height * res)
            br = self.w2s(m.info.origin.position.x + m.info.width * res, m.info.origin.position.y)
            p.drawImage(QtCore.QRectF(tl, br), self._qimg)
            ox, oy = m.info.origin.position.x, m.info.origin.position.y
            info = ['/map: %d x %d cells, %.2f m per cell, frame %s, covers x %.1f..%.1f, y %.1f..%.1f (fixed window of occupancy_grid_mapping_node)'
                    % (m.info.width, m.info.height, res, m.header.frame_id, ox, ox + m.info.width * res, oy, oy + m.info.height * res)]
            p.setPen(QtGui.QPen(QtGui.QColor('#607d8b'), 1, QtCore.Qt.DashLine))
            p.setBrush(QtCore.Qt.NoBrush)
            p.drawRect(QtCore.QRectF(tl, br))
        if m is None:      # grid lines every 1 m near the centre (orientation help)
            p.setPen(QtGui.QPen(QtGui.QColor('#d0d0d0'), 1))
            nx, ny = int(self.width() / self.scale / 2) + 2, int(self.height() / self.scale / 2) + 2
            x0, y0 = int(self.center[0]) - nx, int(self.center[1]) - ny
            for k in range(0, 2 * nx + 1):
                p.drawLine(self.w2s(x0 + k, y0), self.w2s(x0 + k, y0 + 2 * ny))
            for k in range(0, 2 * ny + 1):
                p.drawLine(self.w2s(x0, y0 + k), self.w2s(x0 + 2 * nx, y0 + k))
        # tape points
        tape = h.tape.points()
        p.setPen(QtGui.QPen(QtGui.QColor('#e65100'), 3))
        for x, y in tape:
            p.drawPoint(self.w2s(x, y))
        info.append('tape points: %d (accumulated /lane_tape_points)' % len(tape))
        # homing path
        hp = h.homing
        if hp:
            p.setPen(QtGui.QPen(QtGui.QColor('#8e24aa'), 2, QtCore.Qt.DashLine))
            self._poly(p, hp)
            info.append('/homing_path: %d poses' % len(hp))
        # trail
        tr = list(h.trail.pts)
        if len(tr) > 1:
            p.setPen(QtGui.QPen(QtGui.QColor('#1565c0'), 2))
            self._poly(p, tr)
        info.append('pose trail: %d points' % len(tr))
        # waypoints
        for i, (x, y) in enumerate(h.waypoints):
            cur = i == len(h.waypoints) - 1
            p.setPen(QtGui.QPen(QtGui.QColor('#d81b60' if cur else '#f48fb1'), 2))
            q = self.w2s(x, y)
            p.drawLine(q + QtCore.QPointF(-6, -6), q + QtCore.QPointF(6, 6))
            p.drawLine(q + QtCore.QPointF(-6, 6), q + QtCore.QPointF(6, -6))
            if cur:
                p.drawText(q + QtCore.QPointF(8, -6), 'target')
        info.append('waypoints seen: %d (/target_waypoint)' % len(h.waypoints))
        # checkpoint corrections
        for x, y, cid in h.checkpoints:
            q = self.w2s(x, y)
            p.setPen(QtGui.QPen(QtGui.QColor('#2e7d32'), 2))
            p.setBrush(QtGui.QColor('#a5d6a7'))
            p.drawEllipse(q, 7, 7)
            p.drawText(q + QtCore.QPointF(9, 4), 'fix %d' % cid)
        info.append('checkpoint corrections: %d (/checkpoint_correction)' % len(h.checkpoints))
        if pose is not None:
            fl, fw = h.footprint
            self._footprint(p, pose, fl, fw)
        p.setPen(QtGui.QColor('#222'))
        for i, t in enumerate(info):
            p.drawText(8, 16 + 15 * i, t)
        p.drawText(8, self.height() - 8, 'odom frame, x right, y up. wheel: zoom, drag: pan. %s' % ('pose: x %.2f y %.2f yaw %.0f deg' % (pose[0], pose[1], math.degrees(pose[2])) if pose else 'no /pose yet'))
        p.end()


class TimePlot(QtWidgets.QWidget):
    """Lines of the last N seconds. series: [(label, color, Series)]."""

    def __init__(self, title, unit, series, window=60.0):
        super().__init__()
        self.title, self.unit, self.series, self.window = title, unit, series, window
        self.setMinimumSize(380, 170)

    def paintEvent(self, ev):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        p.fillRect(self.rect(), QtGui.QColor('white'))
        L, R, T, B = 52, 8, 22, 22
        W, H = self.width() - L - R, self.height() - T - B
        now = time.time()
        data = [(lab, col, s.view(now)) for lab, col, s in self.series]
        vals = [v for _, _, d in data for _, v in d]
        lo, hi = V.nice_range(min(vals), max(vals)) if vals else (-1.0, 1.0)
        p.setPen(QtGui.QPen(QtGui.QColor('#999'), 1))
        p.drawRect(L, T, W, H)
        p.setPen(QtGui.QColor('#444'))
        p.drawText(L, 14, '%s [%s]' % (self.title, self.unit))
        for k in range(5):
            y = T + H * k / 4.0
            v = hi - (hi - lo) * k / 4.0
            p.setPen(QtGui.QPen(QtGui.QColor('#e0e0e0'), 1))
            p.drawLine(L, int(y), L + W, int(y))
            p.setPen(QtGui.QColor('#444'))
            p.drawText(2, int(y) + 4, '%.3g' % v)
        for k in range(0, 7):
            x = L + W * k / 6.0
            p.setPen(QtGui.QPen(QtGui.QColor('#eee'), 1))
            p.drawLine(int(x), T, int(x), T + H)
            p.setPen(QtGui.QColor('#444'))
            p.drawText(int(x) - 12, T + H + 14, '%d' % (-self.window + self.window * k / 6.0))
        lx = L + 6
        for lab, col, d in data:
            pen = QtGui.QPen(QtGui.QColor(col), 2)
            p.setPen(pen)
            pts = [QtCore.QPointF(L + W * (1.0 + t / self.window), T + H * (1.0 - (v - lo) / (hi - lo))) for t, v in d]
            if len(pts) > 1:
                p.drawPolyline(QtGui.QPolygonF(pts))
            elif pts:
                p.drawPoint(pts[0])
            last = d[-1][1] if d else None
            txt = '%s %s' % (lab, '-' if last is None else '%.3g' % last)
            p.drawText(lx, T + 14, txt)
            lx += 12 + p.fontMetrics().horizontalAdvance(txt)
        p.end()


class CameraView(QtWidgets.QWidget):
    """Latest camera frame (rate limited by the owner timer) with the lane guide and payload overlay."""

    def __init__(self, hub, down=False):
        super().__init__()
        self.hub = hub
        self.down = down        # True: the downward front camera (camera_down_* geometry, no payload overlay)
        self.qimg = None
        self.note = 'no frame yet'
        self.setMinimumSize(640, 400)

    def set_frame(self, rgb, note):
        self.qimg = QtGui.QImage(rgb.data, rgb.shape[1], rgb.shape[0], rgb.shape[1] * 3, QtGui.QImage.Format_RGB888).copy()
        self.note = note
        self.update()

    def set_qimage(self, qimg, note):
        self.qimg = qimg
        self.note = note
        self.update()

    def paintEvent(self, ev):
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        p.fillRect(self.rect(), QtGui.QColor('#202020'))
        if self.qimg is None:
            p.setPen(QtGui.QColor('white'))
            p.drawText(self.rect(), QtCore.Qt.AlignCenter, self.note)
            p.end()
            return
        r = self.rect()
        sc = min(r.width() / self.qimg.width(), (r.height() - 22) / self.qimg.height())
        w, hh = self.qimg.width() * sc, self.qimg.height() * sc
        ox, oy = (r.width() - w) / 2, 0
        p.drawImage(QtCore.QRectF(ox, oy, w, hh), self.qimg)
        g = self.hub.geo
        # lane guide from /lane_offset_v2 (drawing only; real data of the topic)
        lane = self.hub.last('/lane_offset_v2')
        if lane is not None and self.hub.age('/lane_offset_v2') < 2.0 and self.hub.show_overlay:
            if self.down:
                focal = (g['camera_down_width_px'] / 2.0) / math.tan(g['camera_down_hfov'] / 2.0)
                pts = V.lane_guide_pixels(lane.x, lane.y, g['camera_down_x'], g['camera_down_z'], g['camera_down_pitch'], focal * self.qimg.width() / g['camera_down_width_px'],
                                          self.qimg.width(), self.qimg.height(), d0=0.6, d1=2.0)
            else:
                pts = V.lane_guide_pixels(lane.x, lane.y, g['camera_x'], g['camera_z'], g['camera_pitch'], g['camera_focal_px'] * self.qimg.width() / g['camera_width_px'],
                                          self.qimg.width(), self.qimg.height())
            if len(pts) > 1:
                p.setPen(QtGui.QPen(QtGui.QColor(255, 0, 255), 3))
                p.drawPolyline(QtGui.QPolygonF([QtCore.QPointF(ox + u * sc, oy + v * sc) for u, v in pts]))
                p.drawText(QtCore.QPointF(ox + pts[-1][0] * sc + 6, oy + pts[-1][1] * sc), 'lane centre (offset %.2f m, heading %.2f rad, conf %.2f)' % (lane.x, lane.y, lane.z))
        pl = self.hub.last('/payload_target')
        if not self.down and pl is not None and self.hub.age('/payload_target') < 2.0 and self.hub.show_overlay:
            p.setPen(QtGui.QColor(255, 235, 59))
            p.drawText(QtCore.QPointF(ox + 8, oy + 18), 'payload target (arm_base_link): x %.2f y %.2f z %.2f m' % (pl.point.x, pl.point.y, pl.point.z))
        p.setPen(QtGui.QColor('white'))
        p.drawText(8, self.height() - 6, self.note)
        p.end()
