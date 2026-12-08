#!/usr/bin/env python3
"""IGVC Rover Tuner: a desktop GUI (PyQt5 + rclpy) to read and set node parameters, watch key topics, follow the
real-rover tuning guide and keep profiles. ROS 2 Jazzy.

Start it with tools/tuning/igvc_tuner (sources ROS, then runs this file). It must run on the same ROS_DOMAIN_ID as the rover.
The GUI never publishes /cmd_vel. It publishes only std_msgs/Bool on /estop (E-stop and Clear buttons).

Test mode (no human): QT_QPA_PLATFORM=offscreen ROS_DOMAIN_ID=77 python3 igvc_tuner_gui.py --selftest --shots-dir DIR
"""
import argparse
import collections
import concurrent.futures
import math
import os
import shlex
import shutil
import subprocess
import sys
import threading
import time

import numpy as np
import signal

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import tuner_catalog as C       # noqa: E402
import tuner_profiles as P      # noqa: E402
import tuner_steps as S         # noqa: E402
import tuner_geometry as G      # noqa: E402
import tuner_views as V         # noqa: E402
import tuner_view_widgets as W  # noqa: E402
import tuner_run as RUN         # noqa: E402
import tuner_run_qt as RQ       # noqa: E402
from tuner_catalog import monitor_state   # noqa: E402,F401

from PyQt5 import QtCore, QtGui, QtWidgets   # noqa: E402

REPO_ROOT = P.REPO_ROOT
STOP = {'flag': False}          # set by SIGINT / SIGTERM: every loop of the test modes ends
GREEN, AMBER, RED, GREY = '#2e7d32', '#ef8f00', '#c62828', '#757575'


# =============================================================================================== ROS backend
class Backend:
    """rclpy node in a background executor. Every method may be called from any thread (they block, so call them from a worker)."""

    def __init__(self):
        import rclpy
        from rclpy.executors import MultiThreadedExecutor
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        self.rclpy = rclpy
        self.QoSProfile, self.Rel, self.Dur = QoSProfile, ReliabilityPolicy, DurabilityPolicy
        rclpy.init(args=None)
        self.name = 'igvc_tuner_gui_%d' % os.getpid()
        self.node = rclpy.create_node(self.name)
        self.executor = MultiThreadedExecutor(num_threads=4)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()
        self._clients = {}
        self._lock = threading.Lock()
        self.monitors = {}
        from std_msgs.msg import Bool
        self._Bool = Bool
        self.estop_pub = self.node.create_publisher(Bool, '/estop', QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))

    # ---- graph
    def node_paths(self):
        """Sorted list of full node names ('/local_planner_node'), without this GUI."""
        out = []
        for name, ns in self.node.get_node_names_and_namespaces():
            if name.startswith('igvc_tuner_gui_') or name.startswith('_'):
                continue
            out.append(('' if ns == '/' else ns) + '/' + name)
        return sorted(set(out))

    # ---- parameter services
    def _client(self, path, srv_name, srv_type):
        key = (path, srv_name)
        with self._lock:
            if key not in self._clients:
                self._clients[key] = self.node.create_client(srv_type, path + '/' + srv_name)
            return self._clients[key]

    def _call(self, client, req, timeout):
        if not client.wait_for_service(timeout_sec=timeout):
            raise TimeoutError('service %s not available' % client.srv_name)
        fut = client.call_async(req)
        ev = threading.Event()
        fut.add_done_callback(lambda f: ev.set())
        if not ev.wait(timeout):
            client.remove_pending_request(fut)
            raise TimeoutError('no answer from %s' % client.srv_name)
        return fut.result()

    def get_params(self, path, names, timeout=3.0):
        """{name: (type_id, value)}; type_id 0 = not declared on that node."""
        from rcl_interfaces.srv import GetParameters
        cl = self._client(path, 'get_parameters', GetParameters)
        req = GetParameters.Request()
        req.names = list(names)
        res = self._call(cl, req, timeout)
        return {n: (v.type, _pv_to_py(v)) for n, v in zip(names, res.values)}

    def set_param(self, path, name, value, type_id, timeout=3.0):
        """Returns (ok, reason). type_id: the live type of the parameter (1 bool, 2 int, 3 double, 4 string)."""
        from rcl_interfaces.srv import SetParameters
        from rcl_interfaces.msg import Parameter, ParameterValue
        pv = ParameterValue()
        pv.type = type_id
        if type_id == 1:
            pv.bool_value = bool(value)
        elif type_id == 2:
            pv.integer_value = int(round(float(value)))
        elif type_id == 3:
            pv.double_value = float(value)
        elif type_id == 4:
            pv.string_value = str(value)
        else:
            return False, 'parameter type %d is not supported by the GUI' % type_id
        req = SetParameters.Request()
        req.parameters = [Parameter(name=name, value=pv)]
        res = self._call(self._client(path, 'set_parameters', SetParameters), req, timeout)
        r = res.results[0]
        return bool(r.successful), r.reason

    # ---- E-stop (the only thing the GUI publishes)
    def estop_listeners(self):
        return self.estop_pub.get_subscription_count()

    def publish_estop(self, value):
        m = self._Bool()
        m.data = bool(value)
        self.estop_pub.publish(m)

    # ---- monitor
    def add_monitor(self, topic, msg_cls):
        if topic in self.monitors and self.monitors[topic].msg_cls is msg_cls:
            self.monitors[topic].active = True
            return self.monitors[topic]
        mon = Monitor(self, topic, msg_cls)
        self.monitors[topic] = mon
        return mon

    def topic_types(self):
        """{topic: [type strings]} of the whole graph."""
        return dict(self.node.get_topic_names_and_types())

    def topic_counts(self, topic):
        return self.node.count_publishers(topic), self.node.count_subscribers(topic)

    def measure_topics(self, items, secs=3.0):
        """items: [(topic, msg_cls)]. Raw subscriptions (no deserialisation) for `secs` seconds: {topic: (hz, bytes_per_s)}."""
        stats = {}
        subs = []
        qos = self.QoSProfile(depth=10, reliability=self.Rel.BEST_EFFORT, durability=self.Dur.VOLATILE)
        for topic, cls in items:
            st = {'n': 0, 'b': 0}
            stats[topic] = st

            def cb(data, st=st):
                st['n'] += 1
                st['b'] += len(data)
            try:
                subs.append(self.node.create_subscription(cls, topic, cb, qos, raw=True))
            except Exception:      # noqa: BLE001
                pass
        t0 = time.monotonic()
        time.sleep(secs)
        dt = max(time.monotonic() - t0, 1e-3)
        for s_ in subs:
            self.node.destroy_subscription(s_)
        return {t: (st['n'] / dt, st['b'] / dt) for t, st in stats.items()}

    def shutdown(self):
        try:
            self.executor.shutdown(timeout_sec=1.0)
            self.thread.join(timeout=2.0)
            self.node.destroy_node()
            self.rclpy.shutdown()
        except Exception:      # noqa: BLE001
            pass


def _pv_to_py(v):
    t = v.type
    if t == 1:
        return v.bool_value
    if t == 2:
        return int(v.integer_value)
    if t == 3:
        return float(v.double_value)
    if t == 4:
        return v.string_value
    if t == 6:
        return list(v.bool_array_value)
    if t == 7:
        return [int(x) for x in v.integer_array_value]
    if t == 8:
        return [float(x) for x in v.double_array_value]
    if t == 9:
        return list(v.string_array_value)
    return None


class Monitor:
    """One subscription. The QoS follows the publishers: best-effort normally (fits best-effort and reliable publishers),
    reliable + transient-local when every publisher is latched (so a latched value is still received)."""

    def __init__(self, backend, topic, msg_cls):
        self.b, self.topic, self.msg_cls = backend, topic, msg_cls
        self.times = collections.deque(maxlen=400)
        self.last = None
        self.last_t = None
        self.count = 0
        self.sub = None
        self.qos_key = None
        self.qos_text = ''
        self.pubs = 0
        self.hooks = []          # callables f(msg), run in an executor thread
        self.active = True

    def _cb(self, msg):
        t = time.monotonic()
        self.last, self.last_t = msg, t
        self.times.append(t)
        self.count += 1
        for f in self.hooks:
            try:
                f(msg)
            except Exception:      # noqa: BLE001
                pass

    def close(self):
        self.active = False
        if self.sub is not None:
            self.b.node.destroy_subscription(self.sub)
            self.sub = None
            self.qos_key = None

    def refresh_qos(self):
        b = self.b
        if not self.active:
            return
        infos = b.node.get_publishers_info_by_topic(self.topic)
        self.pubs = len(infos)
        latched = bool(infos) and all(i.qos_profile.durability == b.Dur.TRANSIENT_LOCAL and i.qos_profile.reliability == b.Rel.RELIABLE
                                      for i in infos)
        if self.sub is not None and latched == self.qos_key:
            return
        if self.sub is not None:
            b.node.destroy_subscription(self.sub)
        if latched:
            qos = b.QoSProfile(depth=10, reliability=b.Rel.RELIABLE, durability=b.Dur.TRANSIENT_LOCAL)
            self.qos_text = 'reliable, latched'
        else:
            qos = b.QoSProfile(depth=10, reliability=b.Rel.BEST_EFFORT, durability=b.Dur.VOLATILE)
            self.qos_text = 'best-effort'
        self.sub = b.node.create_subscription(self.msg_cls, self.topic, self._cb, qos)
        self.qos_key = latched

    def rate_hz(self, window=3.0):
        now = time.monotonic()
        ts = [t for t in list(self.times) if now - t <= window]
        if len(ts) < 2 or now - ts[-1] > 2.0:
            return 0.0
        dt = ts[-1] - ts[0]
        return (len(ts) - 1) / dt if dt > 0 else 0.0

    def age(self):
        return None if self.last_t is None else time.monotonic() - self.last_t


# =============================================================================================== monitored topics
def _yaw_deg(q):
    return math.degrees(math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)))


def _fmt_imu(m):
    return 'yaw %.1f deg   wz %.3f rad/s' % (_yaw_deg(m.orientation), m.angular_velocity.z)


def _fmt_scan(m):
    r = [x for x in m.ranges if math.isfinite(x) and x > 0.0]
    return '%d rays, %d valid, nearest %s' % (len(m.ranges), len(r), ('%.2f m' % min(r)) if r else '-')


def _fmt_vo(m):
    return 'x %.3f  y %.3f m/s   quality %.2f' % (m.vector.x, m.vector.y, m.vector.z)


def _fmt_f(unit):
    return lambda m: '%.3f %s' % (m.data, unit)


def _fmt_twist(m):
    return 'v %.3f m/s   w %.3f rad/s' % (m.linear.x, m.angular.z)


def _fmt_pose(m):
    return 'x %.2f  y %.2f  yaw %.1f deg' % (m.pose.position.x, m.pose.position.y, _yaw_deg(m.pose.orientation))


def _fmt_lane(m):
    return 'offset %.3f m  heading %.3f rad  conf %.2f' % (m.x, m.y, m.z)


def _fmt_slip(m):
    return 'ratio %.3f  traction_loss %s' % (m.ratio, m.traction_loss)


def _fmt_limit(m):
    return 'no limit' if m.data <= 0.0 else '%.2f m/s' % m.data


def _fmt_estop(m):
    return 'LATCHED' if m.data else 'clear'


# topic, message type, expected Hz low, expected Hz high (None = event / not in the contract), formatter, note
MONITOR_TOPICS = [
    ('/imu/data', 'sensor_msgs/msg/Imu', 100, 100, _fmt_imu, 'CLAUDE.md section 3: 100 Hz'),
    ('/scan', 'sensor_msgs/msg/LaserScan', 10, 10, _fmt_scan, '10 Hz'),
    ('/vo_speed', 'geometry_msgs/msg/Vector3Stamped', None, None, _fmt_vo, 'per sample; green needs quality >= 0.3'),
    ('/battery_voltage', 'std_msgs/msg/Float32', 5, 5, _fmt_f('V'), '5 Hz'),
    ('/cmd_vel', 'geometry_msgs/msg/Twist', 10, 20, _fmt_twist, '10 to 20 Hz'),
    ('/pose', 'geometry_msgs/msg/PoseStamped', 50, 50, _fmt_pose, '50 Hz'),
    ('/lane_offset_v2', 'geometry_msgs/msg/Vector3', 20, 20, _fmt_lane, '20 Hz'),
    ('/slip_ratio', 'igvc_msgs/msg/SlipRatio', 10, 10, _fmt_slip, '10 Hz'),
    ('/speed_limit', 'std_msgs/msg/Float32', None, None, _fmt_limit, 'event (latched)'),
    ('/estop', 'std_msgs/msg/Bool', None, None, _fmt_estop, 'event'),
]


# =============================================================================================== Qt helpers
class Invoker(QtCore.QObject):
    """Run a callable in the Qt main thread (post() may be called from any thread)."""
    sig = QtCore.pyqtSignal(object)

    def __init__(self):
        super().__init__()
        self.sig.connect(lambda f: f())

    def post(self, f):
        self.sig.emit(f)


class NoWheel(QtCore.QObject):
    """Ignore the mouse wheel on a spin box that has no focus, so scrolling the page never changes a value."""

    def eventFilter(self, obj, ev):
        if ev.type() == QtCore.QEvent.Wheel and not obj.hasFocus():
            ev.ignore()
            return True
        return False


def chip(text, color):
    return 'background:%s; color:white; border-radius:4px; padding:2px 8px; font-weight:bold;' % color


def fmt_val(v):
    if isinstance(v, float):
        return ('%.6g' % v)
    return str(v)


# =============================================================================================== parameter rows
class ParamRow:
    """One catalogue entry: widgets, live value, editor."""

    def __init__(self, win, param, nodebox):
        self.win, self.p, self.box = win, param, nodebox
        self.live = None          # last value read from the node
        self.live_type = 0
        self.state = 'unknown'    # unknown | offline | missing | ok
        p = param
        self.name = QtWidgets.QLabel('<b>%s</b>' % p.name + ('<br><span style="color:#ef8f00">restart needed</span>' if p.restart else ''))
        self.name.setTextFormat(QtCore.Qt.RichText)
        self.name.setToolTip('%s / %s\n%s\n%s' % (p.node, p.name, p.desc,
                                                  'Read once at start: a live set is stored but not used until the node restarts.' if p.restart
                                                  else 'Read again on every cycle: a live set acts at once.'))
        self.live_lbl = QtWidgets.QLabel('-')
        self.live_lbl.setMinimumWidth(80)
        self.live_lbl.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
        self.editor = self._make_editor()
        self.unit = QtWidgets.QLabel(p.unit)
        self.set_btn = QtWidgets.QPushButton('Set')
        self.set_btn.setToolTip('Apply this value to the running node (set_parameters).')
        self.set_btn.setEnabled(False)
        self.def_btn = QtWidgets.QPushButton('Default')
        self.marker = QtWidgets.QLabel('')
        self.marker.setMinimumWidth(130)
        self.result = QtWidgets.QLabel('')
        self.result.setWordWrap(True)
        self.result.setMinimumWidth(150)
        self.desc = QtWidgets.QLabel(p.desc)
        self.desc.setWordWrap(True)
        self.desc.setMinimumWidth(260)
        self.set_btn.clicked.connect(self.apply)
        self.def_btn.clicked.connect(self.fill_default)
        self.help_btn = QtWidgets.QToolButton()
        self.help_btn.setText('?')
        self.help_btn.setToolTip('Help: what it does, how to find it, how to set it')
        self.help_btn.clicked.connect(self.show_help)
        namebox = QtWidgets.QWidget()
        nh = QtWidgets.QHBoxLayout(namebox)
        nh.setContentsMargins(0, 0, 0, 0)
        nh.addWidget(self.name, 1)
        nh.addWidget(self.help_btn, 0, QtCore.Qt.AlignTop)
        self.widgets = [namebox, self.live_lbl, self.editor, self.unit, self._btns(), self.marker, self.result, self.desc]
        self._flash = None

    def _btns(self):
        w = QtWidgets.QWidget()
        h = QtWidgets.QHBoxLayout(w)
        h.setContentsMargins(0, 0, 0, 0)
        h.addWidget(self.set_btn)
        h.addWidget(self.def_btn)
        return w

    def _make_editor(self):
        p = self.p
        if p.kind == 'float':
            e = QtWidgets.QDoubleSpinBox()
            e.setLocale(QtCore.QLocale.c())
            e.setDecimals(p.decimals)
            e.setRange(p.lo, p.hi)
            e.setSingleStep(p.step)
            e.setKeyboardTracking(False)
            e.setValue(p.default if p.lo <= p.default <= p.hi else p.lo)
            e.valueChanged.connect(self._edited)
        elif p.kind == 'int':
            e = QtWidgets.QSpinBox()
            e.setRange(int(p.lo), int(p.hi))
            e.setKeyboardTracking(False)
            e.setValue(int(p.default))
            e.valueChanged.connect(self._edited)
        elif p.kind == 'bool':
            e = QtWidgets.QCheckBox()
            e.setChecked(bool(p.default))
            e.stateChanged.connect(self._edited)
        elif p.kind == 'choice':
            e = QtWidgets.QComboBox()
            e.addItems(p.choices)
            e.currentIndexChanged.connect(self._edited)
        else:
            e = QtWidgets.QLineEdit(str(p.default))
            e.textChanged.connect(self._edited)
        e.setMinimumWidth(110)
        if p.kind in ('float', 'int', 'choice'):
            e.setFocusPolicy(QtCore.Qt.StrongFocus)
            e.installEventFilter(self.win.nowheel)
        if hasattr(e, 'lineEdit') and p.kind in ('float', 'int'):
            e.lineEdit().returnPressed.connect(self.apply)
        elif p.kind == 'str':
            e.returnPressed.connect(self.apply)
        return e

    def show_help(self):
        what, find, how = C.help_for(self.p)
        self.win.show_help('%s  (%s)' % (self.p.name, self.p.node), self.p.desc, what, find, how)

    # ---- values
    def editor_value(self):
        p, e = self.p, self.editor
        if p.kind in ('float', 'int'):
            return e.value()
        if p.kind == 'bool':
            return e.isChecked()
        if p.kind == 'choice':
            return e.currentText()
        return e.text()

    def set_editor(self, v):
        p, e = self.p, self.editor
        e.blockSignals(True)
        try:
            if p.kind == 'float':
                v = float(v)
                if v < e.minimum():
                    e.setMinimum(v)
                if v > e.maximum():
                    e.setMaximum(v)
                e.setValue(v)
            elif p.kind == 'int':
                v = int(v)
                e.setRange(min(e.minimum(), v), max(e.maximum(), v))
                e.setValue(v)
            elif p.kind == 'bool':
                e.setChecked(bool(v))
            elif p.kind == 'choice':
                if str(v) not in [e.itemText(i) for i in range(e.count())]:
                    e.addItem(str(v))
                e.setCurrentText(str(v))
            else:
                e.setText(str(v))
        finally:
            e.blockSignals(False)
        self._edited()

    def baseline(self):
        """(value, 'file'|'default'): the value the launch gives the node (rover_params.yaml) or the code default."""
        cfg = self.win.config.get(self.p.node, {})
        if self.p.name in cfg:
            return cfg[self.p.name], 'file'
        return self.p.default, 'default'

    def fill_default(self):
        v, _ = self.baseline()
        self.set_editor(v)

    # ---- display
    def show_live(self, state, value=None, vtype=0):
        self.state = state
        self.live, self.live_type = value, vtype
        if state == 'ok':
            self.live_lbl.setText(fmt_val(value))
            self.set_editor_unless_dirty(value)
        else:
            self.live_lbl.setText('-')
        self.set_btn.setEnabled(state == 'ok')
        self.refresh_marker()

    def set_editor_unless_dirty(self, value):
        if not getattr(self, '_dirty', False):
            self.set_editor(value)

    def _edited(self, *a):
        self._dirty = self.state == 'ok' and not P.values_equal(self.editor_value(), self.live)
        self.editor.setStyleSheet('background:#fff3cd;' if self._dirty else '')

    def refresh_marker(self):
        if self.state == 'offline':
            self.marker.setText('<span style="color:#757575">node offline</span>')
        elif self.state == 'missing':
            self.marker.setText('<span style="color:#c62828">not on this node</span>')
        elif self.state == 'ok':
            b, src = self.baseline()
            if P.values_equal(b, self.live):
                self.marker.setText('<span style="color:#2e7d32">= %s</span>' % ('YAML file' if src == 'file' else 'code default'))
            else:
                self.marker.setText('<span style="color:#ef8f00"><b>differs</b> from %s (%s)</span>'
                                    % ('YAML file' if src == 'file' else 'code default', fmt_val(b)))
        else:
            self.marker.setText('')

    def apply(self):
        if self.state != 'ok':
            return
        self.win.set_param(self, self.editor_value())

    def flash(self):
        self.name.setStyleSheet('background:#ffe082;')
        QtCore.QTimer.singleShot(2500, lambda: self.name.setStyleSheet(''))


class NodeBox(QtWidgets.QGroupBox):
    """All catalogue rows of one node on one tab."""

    def __init__(self, win, node, params):
        super().__init__()
        self.win, self.node = win, node
        self.setTitle(node)
        self.rows = [ParamRow(win, p, self) for p in params]
        v = QtWidgets.QVBoxLayout(self)
        head = QtWidgets.QHBoxLayout()
        self.status = QtWidgets.QLabel('unknown')
        head.addWidget(self.status)
        head.addStretch(1)
        b1 = QtWidgets.QPushButton('Read live values')
        b1.clicked.connect(lambda: win.read_node(node))
        b2 = QtWidgets.QPushButton('Apply all changed')
        b2.clicked.connect(self.apply_changed)
        b3 = QtWidgets.QPushButton('Fill all with defaults')
        b3.setToolTip('Fills the editors with the YAML / code defaults. Nothing is sent until you press Set or Apply all changed.')
        b3.clicked.connect(lambda: [r.fill_default() for r in self.rows])
        b4 = QtWidgets.QPushButton('Restart node')
        b4.setToolTip('Stops and starts this node again with the values of this tab. Only for a node that the GUI started (Start && stop tab); '
                      'a node of a launch file is restarted with its launch.')
        b4.clicked.connect(lambda: win.restart_node(node))
        for b in (b1, b2, b3, b4):
            head.addWidget(b)
        v.addLayout(head)
        grid = QtWidgets.QGridLayout()
        grid.setHorizontalSpacing(10)
        grid.setVerticalSpacing(4)
        for c, t in enumerate(['Parameter', 'Live value', 'New value', 'Unit', '', 'Compared with', 'Result', 'What it does']):
            lab = QtWidgets.QLabel('<span style="color:#555">%s</span>' % t)
            grid.addWidget(lab, 0, c)
        for r, row in enumerate(self.rows, start=1):
            for c, w in enumerate(row.widgets):
                grid.addWidget(w, r, c, QtCore.Qt.AlignVCenter)
        grid.setColumnStretch(7, 1)
        v.addLayout(grid)

    def set_status(self, online):
        self.status.setText('online' if online else 'offline')
        self.status.setStyleSheet(chip('', GREEN if online else RED))

    def apply_changed(self):
        for r in self.rows:
            if getattr(r, '_dirty', False) and r.state == 'ok':
                r.apply()



# =============================================================================================== data hub of the view tabs
class Hub:
    """Subscribes (through Monitor objects, QoS follows the publishers) to the existing topics of CLAUDE.md section 3 that the view tabs show,
    and keeps the history. Handlers run in executor threads; the GUI thread only reads."""
    SUBS = [
        ('/scan', 'sensor_msgs/msg/LaserScan'), ('/obstacle_list', 'igvc_msgs/msg/ObstacleList'), ('/dynamic_obstacles', 'igvc_msgs/msg/ObstacleList'),
        ('/map', 'nav_msgs/msg/OccupancyGrid'), ('/lane_tape_points', 'sensor_msgs/msg/PointCloud2'), ('/pose', 'geometry_msgs/msg/PoseStamped'),
        ('/odometry/filtered_own', 'nav_msgs/msg/Odometry'), ('/imu/data', 'sensor_msgs/msg/Imu'), ('/vo_speed', 'geometry_msgs/msg/Vector3Stamped'),
        ('/cmd_vel', 'geometry_msgs/msg/Twist'), ('/target_waypoint', 'geometry_msgs/msg/PoseStamped'), ('/homing_path', 'nav_msgs/msg/Path'),
        ('/checkpoint_correction', 'igvc_msgs/msg/CheckpointCorrection'), ('/slip_ratio', 'igvc_msgs/msg/SlipRatio'),
        ('/lane_offset_v2', 'geometry_msgs/msg/Vector3'), ('/battery_voltage', 'std_msgs/msg/Float32'), ('/payload_target', 'geometry_msgs/msg/PointStamped'),
    ] + [('/ultrasonic/' + n_, 'sensor_msgs/msg/Range') for n_ in V.ULTRASONIC_NAMES]
    # preferred first: the JPEG copy (about 15 times smaller than the raw image, for Wi-Fi), then the annotated raw image, then the plain raw image
    CAMERA = [('/camera/image_annotated/compressed', 'sensor_msgs/msg/CompressedImage'), ('/camera/image_annotated', 'sensor_msgs/msg/Image'),
              ('/camera/image_raw', 'sensor_msgs/msg/Image')]

    # the downward front camera (second webcam): the JPEG copy first, then the raw image (no annotated image exists for it)
    CAMERA_DOWN = [('/camera_down/image_raw/compressed', 'sensor_msgs/msg/CompressedImage'), ('/camera_down/image_raw', 'sensor_msgs/msg/Image')]

    def __init__(self, backend):
        import importlib
        self.b = backend
        try:
            g = G.read_values()
        except Exception:      # noqa: BLE001
            g = {}
        d = {'footprint_length': 0.954, 'footprint_width': 0.733, 'lidar_x': 0.425, 'camera_x': 0.325, 'camera_z': 0.4, 'camera_pitch': 0.0,
             'camera_focal_px': 453.4, 'camera_width_px': 640, 'camera_down_x': 0.40, 'camera_down_z': 0.30, 'camera_down_pitch': 0.611,
             'camera_down_hfov': 1.4, 'camera_down_width_px': 640, 'chassis_length': 0.75, 'chassis_width': 0.45, 'ultrasonic_corner_inset_x': 0.04,
             'ultrasonic_corner_inset_y': 0.03, 'ultrasonic_rear_inset_x': 0.03, 'ultrasonic_fl_yaw': 0.7854, 'ultrasonic_fr_yaw': -0.7854,
             'ultrasonic_rl_yaw': 2.3562, 'ultrasonic_rr_yaw': -2.3562, 'ultrasonic_rear_yaw': 3.1416, 'ultrasonic_fov': 0.5236,
             'ultrasonic_min_range': 0.05, 'ultrasonic_max_range': 2.5}
        self.geo = {k: float(g.get(k, v)) for k, v in d.items()}
        self.lidar_x = self.geo['lidar_x']
        self.footprint = (self.geo['footprint_length'], self.geo['footprint_width'])
        self.series = {k: V.Series() for k in ('cmd_v', 'odom_v', 'vo_x', 'cmd_w', 'odom_w', 'vo_q', 'yaw', 'x', 'y', 'slip', 'batt')}
        self.pose_hist = collections.deque(maxlen=800)
        self.tape, self.trail = V.TapeAccumulator(), V.Trail()
        self.homing, self.waypoints, self.checkpoints = [], [], []
        self.dyn_vel, self._dyn_prev = [], None
        self.show_overlay = True
        self.errors = {}
        self._imu_t = 0.0
        self.mons = {}
        handlers = {'/pose': self._pose_cb, '/odometry/filtered_own': self._odom_cb, '/imu/data': self._imu_cb, '/vo_speed': self._vo_cb,
                    '/cmd_vel': self._cmd_cb, '/slip_ratio': lambda m: self.series['slip'].add(time.time(), m.ratio),
                    '/battery_voltage': lambda m: self.series['batt'].add(time.time(), m.data), '/dynamic_obstacles': self._dyn_cb,
                    '/lane_tape_points': self._tape_cb, '/homing_path': self._homing_cb, '/target_waypoint': self._wp_cb,
                    '/checkpoint_correction': lambda m: self.checkpoints.append((float(m.x), float(m.y), int(m.checkpoint_id)))}
        for topic, typ in self.SUBS + self.CAMERA + self.CAMERA_DOWN:
            pkg, _, name = typ.split('/')
            try:
                cls = getattr(importlib.import_module(pkg + '.msg'), name)
            except Exception as e:      # noqa: BLE001
                self.errors[topic] = 'cannot import %s: %s' % (typ, e)
                continue
            mon = backend.add_monitor(topic, cls)
            if topic in handlers:
                mon.hooks.append(handlers[topic])
            self.mons[topic] = mon
        self.camera_on = True
        self.cam_topic = self.CAMERA[1][0]
        self.cam_down_topic = self.CAMERA_DOWN[1][0]
        for t, _ in self.CAMERA + self.CAMERA_DOWN:     # images are subscribed only when chosen (pick_camera): a raw image is heavy
            if t in self.mons:
                self.mons[t].active = False

    # ---- access for the GUI thread
    def last(self, topic):
        m = self.mons.get(topic)
        return None if m is None else m.last

    def age(self, topic):
        m = self.mons.get(topic)
        a = None if m is None else m.age()
        return 1e9 if a is None else a

    def rate(self, topic):
        m = self.mons.get(topic)
        return 0.0 if m is None else m.rate_hz()

    def ultrasonic(self):
        """[(name, (x, y, yaw), range_m or None, age_s)] of the 5 ultrasonic sensors (poses from robot_geometry.yaml, range from /ultrasonic/<name>)."""
        out = []
        for n, pose in V.ultrasonic_poses(self.geo).items():
            m = self.last('/ultrasonic/' + n)
            r = None if m is None else float(m.range)
            out.append((n, pose, r, self.age('/ultrasonic/' + n)))
        return out

    def pose(self):
        return self.pose_hist[-1][1:4] if self.pose_hist else None

    def set_camera(self, on):
        self.camera_on = on
        if not on:
            for t, _ in self.CAMERA + self.CAMERA_DOWN:
                if t in self.mons:
                    self.mons[t].close()
        else:
            self.cam_topic = None
            self.cam_down_topic = None
            self.pick_camera()

    def pick_camera(self):
        """Choose the lightest image topic that has a publisher (compressed, annotated, raw) and subscribe only to that one."""
        if not self.camera_on:
            return
        chosen = None
        for t, _ in self.CAMERA:
            if t in self.mons and self.b.node.count_publishers(t) > 0:
                chosen = t
                break
        chosen = chosen or self.CAMERA[1][0]
        if chosen == self.cam_topic:
            return
        self.cam_topic = chosen
        for t, _ in self.CAMERA:
            if t in self.mons and t != chosen:
                self.mons[t].close()
        if chosen in self.mons:
            self.mons[chosen].active = True

    def camera_topic(self):
        return self.cam_topic

    def pick_camera_down(self):
        """Same for the down camera, but only while its tab is shown (the caller): the JPEG copy if it has a publisher, else the raw image."""
        if not self.camera_on:
            return
        chosen = None
        for t, _ in self.CAMERA_DOWN:
            if t in self.mons and self.b.node.count_publishers(t) > 0:
                chosen = t
                break
        chosen = chosen or self.CAMERA_DOWN[1][0]
        if chosen == self.cam_down_topic:
            return
        self.cam_down_topic = chosen
        for t, _ in self.CAMERA_DOWN:
            if t in self.mons and t != chosen:
                self.mons[t].close()
        if chosen in self.mons:
            self.mons[chosen].active = True

    def camera_down_topic(self):
        return self.cam_down_topic

    # ---- handlers
    def _pose_cb(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        q = m.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose_hist.append((t, m.pose.position.x, m.pose.position.y, yaw))
        self.trail.add(m.pose.position.x, m.pose.position.y)
        now = time.time()
        self.series['x'].add(now, m.pose.position.x)
        self.series['y'].add(now, m.pose.position.y)

    def _odom_cb(self, m):
        now = time.time()
        self.series['odom_v'].add(now, m.twist.twist.linear.x)
        self.series['odom_w'].add(now, m.twist.twist.angular.z)

    def _cmd_cb(self, m):
        now = time.time()
        self.series['cmd_v'].add(now, m.linear.x)
        self.series['cmd_w'].add(now, m.angular.z)

    def _vo_cb(self, m):
        now = time.time()
        self.series['vo_x'].add(now, m.vector.x)
        self.series['vo_q'].add(now, m.vector.z)

    def _imu_cb(self, m):
        now = time.time()
        if now - self._imu_t >= 0.1:
            self._imu_t = now
            self.series['yaw'].add(now, V.yaw_deg(m.orientation))

    def _dyn_cb(self, m):
        now = time.time()
        pose = self.pose()
        cur = [(o.x, o.y) for o in m.obstacles]
        if pose is None or not cur:
            self.dyn_vel, self._dyn_prev = [None] * len(cur), None
            return
        world = V.base_to_world(V.lidar_circles_to_base([(x, y, 0.0) for x, y in cur], self.lidar_x)[:, :2], pose)
        vel = [None] * len(cur)
        if self._dyn_prev is not None:
            vw = V.estimate_velocities(self._dyn_prev[1], world, now - self._dyn_prev[0])
            c, s = math.cos(pose[2]), math.sin(pose[2])
            vel = [None if v is None else (c * v[0] + s * v[1], -s * v[0] + c * v[1]) for v in vw]
        self.dyn_vel, self._dyn_prev = vel, (now, world)

    def _tape_cb(self, m):
        from sensor_msgs_py import point_cloud2
        arr = point_cloud2.read_points(m, field_names=('x', 'y'), skip_nans=True)
        try:
            pts = np.column_stack([arr['x'], arr['y']])
        except (IndexError, TypeError, ValueError):
            pts = np.array([[a[0], a[1]] for a in arr], dtype=float).reshape(-1, 2)
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.tape.add(pts, V.pose_at(list(self.pose_hist), t))

    def _homing_cb(self, m):
        self.homing = [(ps.pose.position.x, ps.pose.position.y) for ps in m.poses]

    def _wp_cb(self, m):
        p = (m.pose.position.x, m.pose.position.y)
        if not self.waypoints or math.hypot(p[0] - self.waypoints[-1][0], p[1] - self.waypoints[-1][1]) > 1e-6:
            self.waypoints.append(p)


# =============================================================================================== main window
class MainWindow(QtWidgets.QMainWindow):
    def __init__(self, backend, profile_path=None, light=False):
        super().__init__()
        self.setWindowTitle('IGVC Rover Tuner')
        self.backend = backend
        self.light = light
        self.hub = Hub(backend)
        self.registry = RQ.ProcessRegistry()
        self.inv = Invoker()
        self.pool = concurrent.futures.ThreadPoolExecutor(max_workers=6)
        self.nowheel = NoWheel()
        self.config = P.config_baseline(P.CONFIG_FILE, set(c.node for c in C.CATALOG))
        self.live_paths = {}                 # short node name -> full path
        self.boxes = {}                      # node -> list of NodeBox (a node can be on several tabs)
        self.tab_index = {}
        self.read_pending = set()
        self.estop_msgs = []
        self.profile_path = profile_path or P.DEFAULT_PROFILE
        self._build_ui()
        self._setup_monitor()
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh_nodes)
        self.timer.start(2500)
        self.mon_timer = QtCore.QTimer(self)
        self.mon_timer.timeout.connect(self.update_monitor)
        self.mon_timer.start(500)
        self.qos_timer = QtCore.QTimer(self)
        self.qos_timer.timeout.connect(self._refresh_qos)
        self.qos_timer.start(3000)
        self.view_timer = QtCore.QTimer(self)
        self.view_timer.timeout.connect(self.update_views)
        self.cam_timer = QtCore.QTimer(self)
        self.cam_timer.timeout.connect(self.update_camera)
        self.topic_timer = QtCore.QTimer(self)
        self.topic_timer.timeout.connect(self.update_topic_tree)
        self.topic_timer.start(500)
        self.set_light(self.light)
        self.refresh_nodes()
        self._refresh_qos()
        self.load_progress()
        self.geo_redraw()

    # ---- background work
    def bg(self, fn, ok=None, err=None):
        def run():
            try:
                res = fn()
            except Exception as e:      # noqa: BLE001
                if err:
                    self.inv.post(lambda e=e: err(e))
                return
            if ok:
                self.inv.post(lambda: ok(res))
        self.pool.submit(run)

    def shutdown(self):
        for t in (self.timer, self.mon_timer, self.qos_timer, self.view_timer, self.cam_timer, self.topic_timer):
            t.stop()
        try:
            self.pool.shutdown(wait=False, cancel_futures=True)
        except Exception:      # noqa: BLE001
            pass
        self.registry.stop_all()

    def say(self, text):
        self.statusBar().showMessage(text, 15000)

    # ---- UI
    def _build_ui(self):
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        root = QtWidgets.QVBoxLayout(central)
        root.addWidget(self._build_topbar())
        self.tabs = QtWidgets.QTabWidget()
        root.addWidget(self.tabs, 1)
        self.tabs.addTab(self._build_connection(), 'Connection')
        for tab in C.TABS:
            w = self._build_param_tab(tab)
            self.tab_index[tab] = self.tabs.addTab(w, '%s (%d)' % (tab, len(C.params_for_tab(tab))))
        self.tab_index['Geometry & mounts'] = self.tabs.addTab(self._build_geometry(), 'Geometry && mounts (%d)' % len(G.ITEMS))
        self.tabs.addTab(self._build_monitor(), 'Live monitor')
        self.tabs.addTab(self._build_lidar(), 'LiDAR')
        self.tabs.addTab(self._build_map(), 'Map')
        self.tabs.addTab(self._build_plots(), 'Velocity && localization')
        self.tabs.addTab(self._build_topics(), 'Topics')
        self.tabs.addTab(self._build_camera(), 'Camera')
        self.tabs.addTab(self._build_camera_down(), 'Down camera')
        self.calib = RQ.CalibTab(self)
        self.start_tab = RQ.StartTab(self)
        self.tabs.addTab(self.calib, 'Calibration')
        self.tabs.addTab(self.start_tab, 'Start && stop')
        self.tabs.addTab(self._build_guided(), 'Guided tuning')
        self.tabs.addTab(self._build_profiles(), 'Profiles')
        self.help_dock = QtWidgets.QDockWidget('Help', self)
        self.help_dock.setFeatures(QtWidgets.QDockWidget.DockWidgetMovable | QtWidgets.QDockWidget.DockWidgetClosable)
        self.help_view = QtWidgets.QTextBrowser()
        self.help_view.setMinimumWidth(360)
        self.help_dock.setWidget(self.help_view)
        self.addDockWidget(QtCore.Qt.RightDockWidgetArea, self.help_dock)
        self.help_view.setHtml('<h3>Help</h3><p>Click the <b>?</b> button next to a parameter. This panel then shows three parts:</p>'
                               '<ol><li>What it does</li><li>How to find or calculate it</li><li>How to set it</li></ol>'
                               '<p>Texts come from <code>tools/tuning/tuner_catalog.py</code> and <code>tuner_geometry.py</code>. '
                               'The same texts are in <code>docs/bringup/TUNING_PARAMETERS.md</code>.</p>')
        self.statusBar().showMessage('Starting.')

    def show_help(self, title, short, what, find, how):
        import html
        e = html.escape
        self.help_dock.show()
        self.help_view.setHtml(
            '<h3>%s</h3><p style="color:#555">%s</p>'
            '<p><b>1. What it does</b><br>%s</p><p><b>2. How to find or calculate it</b><br>%s</p><p><b>3. How to set it</b><br>%s</p>'
            % (e(title), e(short), e(what), e(find), e(how)))
        self.help_title = title

    def _build_topbar(self):
        f = QtWidgets.QFrame()
        f.setFrameShape(QtWidgets.QFrame.StyledPanel)
        h = QtWidgets.QHBoxLayout(f)
        dom = os.environ.get('ROS_DOMAIN_ID', '0 (not set)')
        left = QtWidgets.QVBoxLayout()
        self.domain_lbl = QtWidgets.QLabel('<b>ROS_DOMAIN_ID = %s</b>' % dom)
        self.domain_lbl.setStyleSheet('font-size:15px;')
        self.domain_lbl.setToolTip('The rover and this PC must use the same value.')
        self.count_lbl = QtWidgets.QLabel('0 nodes')
        left.addWidget(self.domain_lbl)
        left.addWidget(self.count_lbl)
        h.addLayout(left)
        grid = QtWidgets.QGridLayout()
        self.chips = {}
        for i, n in enumerate(C.EXPECTED_NODES):
            lab = QtWidgets.QLabel(n)
            lab.setAlignment(QtCore.Qt.AlignCenter)
            lab.setStyleSheet(chip('', RED))
            lab.setToolTip('%s: not found' % n)
            self.chips[n] = lab
            grid.addWidget(lab, i // 5, i % 5)
        h.addLayout(grid, 1)
        self.estop_btn = QtWidgets.QPushButton('E-STOP')
        self.estop_btn.setMinimumSize(170, 64)
        self.estop_btn.setStyleSheet('background:#b71c1c; color:white; font-size:24px; font-weight:bold; border-radius:8px;')
        self.estop_btn.setToolTip('Publishes true on /estop (std_msgs/Bool). The Mega latches and zeroes the motors.')
        self.estop_btn.clicked.connect(self.do_estop)
        self.clear_btn = QtWidgets.QPushButton('Clear E-stop')
        self.clear_btn.setMinimumHeight(64)
        self.clear_btn.setToolTip('Publishes true, then false on /estop. One false alone does not clear the latch.')
        self.clear_btn.clicked.connect(self.do_clear_estop)
        self.estop_lbl = QtWidgets.QLabel('E-stop: no event seen')
        self.light_chk = QtWidgets.QCheckBox('Light mode')
        self.light_chk.setToolTip('For ssh -X or slow Wi-Fi: no camera, slower plots and views. Set automatically when the GUI starts in an ssh session.')
        self.light_chk.setChecked(self.light)
        self.light_chk.toggled.connect(self.set_light)
        col = QtWidgets.QVBoxLayout()
        col.addWidget(self.estop_lbl)
        col.addWidget(self.light_chk)
        h.addLayout(col)
        h.addWidget(self.estop_btn)
        h.addWidget(self.clear_btn)
        return f

    def _build_connection(self):
        w = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(w)
        info = QtWidgets.QLabel(
            'ROS_DOMAIN_ID = <b>%s</b> &nbsp; RMW_IMPLEMENTATION = %s &nbsp; ROS_LOCALHOST_ONLY = %s &nbsp; ROS_AUTOMATIC_DISCOVERY_RANGE = %s'
            % (os.environ.get('ROS_DOMAIN_ID', '0 (not set)'), os.environ.get('RMW_IMPLEMENTATION', 'default'),
               os.environ.get('ROS_LOCALHOST_ONLY', 'not set'), os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE', 'not set')))
        info.setTextFormat(QtCore.Qt.RichText)
        v.addWidget(info)
        v.addWidget(QtWidgets.QLabel('The rover must show here. If the list is empty: check ROS_DOMAIN_ID on both computers, the network '
                                     '(multicast, firewall) and that the stack is running. See docs/bringup/TUNING_GUI.md, section Troubleshooting.'))
        h = QtWidgets.QHBoxLayout()
        b = QtWidgets.QPushButton('Refresh node list')
        b.clicked.connect(self.refresh_nodes)
        b2 = QtWidgets.QPushButton('Read all parameters')
        b2.clicked.connect(self.read_all)
        h.addWidget(b)
        h.addWidget(b2)
        b3 = QtWidgets.QPushButton('Check connection')
        b3.setToolTip('Lists the nodes of this ROS_DOMAIN_ID and which expected nodes are missing.')
        b3.clicked.connect(self.check_connection)
        h.addWidget(b3)
        h.addStretch(1)
        v.addLayout(h)
        self.conn_out = QtWidgets.QPlainTextEdit()
        self.conn_out.setReadOnly(True)
        self.conn_out.setMaximumHeight(120)
        self.conn_out.setPlainText('Press "Check connection" to test the link to the rover.')
        v.addWidget(self.conn_out)
        self.node_list = QtWidgets.QTableWidget(0, 3)
        self.node_list.setHorizontalHeaderLabels(['Live node', 'Expected by the stack', 'Parameters in this GUI'])
        self.node_list.horizontalHeader().setStretchLastSection(True)
        self.node_list.setColumnWidth(0, 320)
        self.node_list.setColumnWidth(1, 200)
        self.node_list.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        v.addWidget(self.node_list, 1)
        return w

    def _build_param_tab(self, tab):
        scroll = QtWidgets.QScrollArea()
        scroll.setWidgetResizable(True)
        inner = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(inner)
        note = QtWidgets.QLabel('Yellow field = value not sent yet. <b>Set</b> sends it to the running node. <span style="color:#ef8f00">restart needed</span> '
                                '= the node reads this value once at start: a live set is stored but not used until the node restarts. '
                                '<b>Default</b> fills the editor with the YAML value (or the code default when the YAML has none); press Set to send it.')
        note.setWordWrap(True)
        note.setTextFormat(QtCore.Qt.RichText)
        v.addWidget(note)
        nodes = []
        for p in C.params_for_tab(tab):
            if p.node not in nodes:
                nodes.append(p.node)
        for n in nodes:
            box = NodeBox(self, n, [p for p in C.params_for_tab(tab) if p.node == n])
            self.boxes.setdefault(n, []).append(box)
            v.addWidget(box)
        v.addStretch(1)
        scroll.setWidget(inner)
        scroll.setObjectName('scroll_' + tab)
        return scroll

    # ---- graph / reading
    def refresh_nodes(self):
        self.bg(self.backend.node_paths, self._on_nodes)

    def _on_nodes(self, paths):
        new = {p.split('/')[-1]: p for p in paths}
        appeared = [n for n in new if n not in self.live_paths]
        gone = [n for n in self.live_paths if n not in new]
        self.live_paths = new
        up = 0
        for n, lab in self.chips.items():
            ok = n in new
            up += ok
            lab.setStyleSheet(chip('', GREEN if ok else RED))
            lab.setToolTip('%s: %s' % (n, 'running (%s)' % new[n] if ok else 'not found on this ROS_DOMAIN_ID'))
        self.count_lbl.setText('%d nodes live, %d of %d expected up' % (len(new), up, len(C.EXPECTED_NODES)))
        self.node_list.setRowCount(len(new))
        for i, (n, p) in enumerate(sorted(new.items())):
            cnt = len(C.params_for_node(n))
            for c, t in enumerate([p, 'yes' if n in C.EXPECTED_NODES else '', str(cnt) if cnt else '']):
                self.node_list.setItem(i, c, QtWidgets.QTableWidgetItem(t))
        for n in gone + appeared:
            for b in self.boxes.get(n, []):
                b.set_status(n in new)
            if n in gone:
                for b in self.boxes.get(n, []):
                    for r in b.rows:
                        r.show_live('offline')
        for node, boxes in self.boxes.items():
            for b in boxes:
                b.set_status(node in new)
                if node not in new:
                    for r in b.rows:
                        if r.state == 'unknown':
                            r.show_live('offline')
        for n in appeared:
            if n in self.boxes:
                self.read_node(n)

    def read_node(self, node, then=None):
        """Read every catalogue parameter of one node with get_parameters; update all rows."""
        path = self.live_paths.get(node)
        rows = [r for b in self.boxes.get(node, []) for r in b.rows]
        if not path:
            for r in rows:
                r.show_live('offline')
            if then:
                then()
            return
        names = [p.name for p in C.params_for_node(node)]

        def done(res):
            for r in rows:
                t, v = res.get(r.p.name, (0, None))
                if t == 0:
                    r.show_live('missing')
                else:
                    r.show_live('ok', v, t)
            self.say('%s: %d values read' % (node, sum(1 for t, _ in res.values() if t)))
            if then:
                then()

        def fail(e):
            for r in rows:
                r.show_live('offline')
            self.say('%s: cannot read parameters (%s)' % (node, e))
            if then:
                then()
        self.bg(lambda: self.backend.get_params(path, names), done, fail)

    def read_all(self, then=None):
        nodes = list(self.boxes)
        pending = {'n': len(nodes)}

        def one():
            pending['n'] -= 1
            if pending['n'] == 0 and then:
                then()
        if not nodes:
            if then:
                then()
        for n in nodes:
            self.read_node(n, one)

    def live_snapshot(self):
        """{node: {name: value}} of every row with a live value (deduplicated)."""
        out = {}
        for node, boxes in self.boxes.items():
            for b in boxes:
                for r in b.rows:
                    if r.state == 'ok':
                        out.setdefault(node, {})[r.p.name] = r.live
        return out

    def row(self, node, name):
        for b in self.boxes.get(node, []):
            for r in b.rows:
                if r.p.name == name:
                    return r
        return None

    def set_param(self, row, value, then=None):
        path = self.live_paths.get(row.p.node)
        if not path:
            row.result.setText('<span style="color:#c62828">node offline</span>')
            return
        row.result.setText('sending ...')

        def work():
            ok, why = self.backend.set_param(path, row.p.name, value, row.live_type)
            back = self.backend.get_params(path, [row.p.name]).get(row.p.name, (0, None))
            return ok, why, back

        def done(res):
            ok, why, (t, v) = res
            if ok:
                row._dirty = False
                row.show_live('ok', v, t)
                row.editor.setStyleSheet('')
                msg = 'set, read back %s' % fmt_val(v)
                if row.p.restart:
                    msg += '. Restart %s to use it.' % row.p.node
                row.result.setText('<span style="color:#2e7d32">%s</span>' % msg)
            else:
                row.result.setText('<span style="color:#c62828">failed: %s</span>' % (why or 'refused'))
            self.say('%s %s = %s: %s' % (row.p.node, row.p.name, fmt_val(value), 'ok' if ok else 'failed (%s)' % why))
            if then:
                then(ok, why, v)

        def fail(e):
            row.result.setText('<span style="color:#c62828">failed: %s</span>' % e)
            if then:
                then(False, str(e), None)
        self.bg(work, done, fail)

    def jump_to(self, node, name):
        """Open the tab that holds the parameter and flash its row."""
        for p in C.CATALOG:
            if p.node == node and p.name == name:
                self.tabs.setCurrentIndex(self.tab_index[p.tab])
                scroll = self.tabs.widget(self.tab_index[p.tab])
                for b in self.boxes.get(node, []):
                    for r in b.rows:
                        if r.p.name == name and scroll.isAncestorOf(r.name):
                            scroll.ensureWidgetVisible(r.name, 50, 120)
                            r.flash()
                            return
        self.say('parameter %s / %s is not in the catalogue' % (node, name))

    # ---- E-stop
    def do_estop(self):
        n = self.backend.estop_listeners()
        for i in range(5):
            QtCore.QTimer.singleShot(100 * i, lambda: self.backend.publish_estop(True))
        txt = 'E-STOP sent (true on /estop, 5 times)'
        if n == 0:
            txt += '. WARNING: nothing listens on /estop. Press the hardware E-stop!'
        self.estop_lbl.setText(txt)
        self.say(txt)

    def do_clear_estop(self):
        if QtWidgets.QMessageBox.question(self, 'Clear E-stop', 'Clear the E-stop?\n\nWheels must be clear and nobody near the rover. '
                                          'The hardware E-stop switch must be released. The GUI sends true, then false.') != QtWidgets.QMessageBox.Yes:
            return
        self.backend.publish_estop(True)
        QtCore.QTimer.singleShot(1000, lambda: self.backend.publish_estop(False))
        self.estop_lbl.setText('Clear sent: true, then false on /estop')
        self.say('Clear sent: true, then false on /estop')


    # ---- geometry tab
    def _build_geometry(self):
        w = QtWidgets.QWidget()
        h = QtWidgets.QHBoxLayout(w)
        left = QtWidgets.QVBoxLayout()
        note = QtWidgets.QLabel(
            'Every size and mount point of the rover lives in <b>%s</b> (the URDF and the nodes read it). Edit the numbers here to match the real rover. '
            '<b>Apply to running nodes</b> sets the parameters of the live nodes. <b>Save to YAML</b> shows a diff, asks, and keeps a .bak copy. '
            'Axes (REP 103): x forward, y left, z up. Roll turns about x (+ = right side down), pitch about y (+ = nose down), yaw about z (+ = turn left). '
            'Orange = the node or file reads the value only when it starts: restart it.' % os.path.relpath(G.GEOMETRY_FILE, REPO_ROOT))
        note.setWordWrap(True)
        note.setTextFormat(QtCore.Qt.RichText)
        left.addWidget(note)
        bar = QtWidgets.QHBoxLayout()
        for text, fn, tip in [
                ('Read live values', self.geo_read_live, 'Read the parameters of the running nodes that use each geometry value.'),
                ('Apply to running nodes', self.geo_apply_live, 'Set every changed value on the running nodes (set_parameters).'),
                ('Save to YAML ...', self.geo_save, 'Diff, confirmation, .bak copy.'),
                ('Reload from file', self.geo_reload, 'Throw away the edits and read the file again.'),
                ('Regenerate Mega header', self.geo_header, 'Runs tools/geometry/gen_firmware_geometry.py in a terminal (needed after wheel_radius or track_width).'),
                ('TF check', self.geo_tf_check, 'Runs the ros2-troubleshooting check_tf_tree.py (needs a running robot_state_publisher).')]:
            b = QtWidgets.QPushButton(text)
            b.setToolTip(tip)
            b.clicked.connect(fn)
            bar.addWidget(b)
        left.addLayout(bar)
        self.geo_out = QtWidgets.QLabel('')
        self.geo_out.setWordWrap(True)
        left.addWidget(self.geo_out)
        scroll = QtWidgets.QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setObjectName('scroll_geometry')
        inner = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(inner)
        self.geo_rows = {}
        for grp in G.GROUPS:
            box = QtWidgets.QGroupBox(grp)
            grid = QtWidgets.QGridLayout(box)
            grid.setVerticalSpacing(4)
            for c, t in enumerate(['Value', 'Edit', 'Unit', 'In file', 'On running nodes', 'Used by']):
                grid.addWidget(QtWidgets.QLabel('<span style="color:#555">%s</span>' % t), 0, c)
            r = 1
            for item in [i for i in G.ITEMS if i.group == grp]:
                row = GeoRow(self, item)
                self.geo_rows[item.key] = row
                for c, wd in enumerate(row.widgets):
                    grid.addWidget(wd, r, c, QtCore.Qt.AlignVCenter)
                r += 1
            grid.setColumnStretch(5, 1)
            v.addWidget(box)
        v.addWidget(QtWidgets.QLabel('<b>Left fixed on purpose:</b><br>' + '<br>'.join('%s: %s' % (a, b) for a, b in G.LEFT_FIXED)))
        v.addStretch(1)
        scroll.setWidget(inner)
        left.addWidget(scroll, 1)
        h.addLayout(left, 5)
        right = QtWidgets.QVBoxLayout()
        self.geo_top = GeometryView('top', self.geo_value)
        self.geo_side = GeometryView('side', self.geo_value)
        right.addWidget(self.geo_top)
        right.addWidget(self.geo_side)
        right.addStretch(1)
        h.addLayout(right, 3)
        self.geo_live = {}          # (node, param) -> (type, value)
        self.geo_reload()
        return w

    def geo_value(self, key):
        r = self.geo_rows.get(key)
        return r.value() if r is not None else 0.0

    def geo_redraw(self):
        self.geo_top.update()
        self.geo_side.update()

    def geo_reload(self):
        try:
            vals = G.read_values()
        except Exception as e:      # noqa: BLE001
            self.geo_out.setText('<span style="color:#c62828">cannot read %s: %s</span>' % (G.GEOMETRY_FILE, e))
            return
        for k, r in self.geo_rows.items():
            if k in vals:
                r.set_file(vals[k])
            else:
                r.file_lbl.setText('missing')
        self.geo_out.setText('Values read from %s' % G.GEOMETRY_FILE)
        self.geo_redraw()

    def _geo_nodes(self):
        nodes = {}
        for it in G.ITEMS:
            for n, par, lv in it.targets:
                nodes.setdefault(n, set()).add(par)
        return nodes

    def geo_read_live(self, then=None):
        nodes = self._geo_nodes()
        pending = {'n': len(nodes)}
        if not nodes:
            return
        for n, pars in nodes.items():
            path = self.live_paths.get(n)

            def done(res, n=n):
                for par, tv in res.items():
                    self.geo_live[(n, par)] = tv
                self._geo_fin(pending, then)

            def fail(e, n=n):
                self._geo_fin(pending, then)
            if not path:
                self._geo_fin(pending, then)
                continue
            self.bg(lambda path=path, pars=sorted(pars): self.backend.get_params(path, pars), done, fail)

    def _geo_fin(self, pending, then):
        pending['n'] -= 1
        if pending['n'] > 0:
            return
        for it in G.ITEMS:
            row = self.geo_rows[it.key]
            vals = [(n, self.geo_live.get((n, par))) for n, par, lv in it.targets if n in self.live_paths]
            vals = [(n, tv[1]) for n, tv in vals if tv and tv[0]]
            if not it.targets:
                row.live_lbl.setText('<span style="color:#757575">no node parameter</span>')
            elif not vals:
                row.live_lbl.setText('<span style="color:#757575">nodes offline</span>')
            else:
                bad = [n.replace('_node', '') for n, v in vals if not P.values_equal(v, row.value(), rel=1e-6, abs_=1e-6)]
                if bad:
                    row.live_lbl.setText('<span style="color:#ef8f00">differs: %s (%s)</span>' % (', '.join(bad), fmt_val(vals[0][1])))
                else:
                    row.live_lbl.setText('<span style="color:#2e7d32">all %d match</span>' % len(vals))
        if then:
            then()

    def geo_apply_live(self, then=None):
        """Set every target parameter whose live value differs from the editor. Reports which ones need a restart."""
        def go():
            jobs = []
            for it in G.ITEMS:
                val = self.geo_rows[it.key].value()
                for n, par, lv in it.targets:
                    path = self.live_paths.get(n)
                    tv = self.geo_live.get((n, par))
                    if path and tv and tv[0] and not P.values_equal(tv[1], val, rel=1e-9, abs_=1e-9):
                        jobs.append((it, n, par, lv, path, tv[0], val))
            if not jobs:
                self.geo_out.setText('Nothing to apply: every running node already holds the editor values.')
                if then:
                    then(0, 0, [])
                return

            def work():
                out = []
                for it, n, par, lv, path, t, val in jobs:
                    ok, why = self.backend.set_param(path, par, val, t)
                    out.append((n, par, lv, ok, why))
                return out

            def done(res):
                okn = sum(1 for r in res if r[3])
                restart = sorted({r[0] for r in res if r[3] and not r[2]})
                bad = ['%s.%s: %s' % (r[0], r[1], r[4]) for r in res if not r[3]]
                txt = 'Set %d of %d node parameters.' % (okn, len(res))
                if restart:
                    txt += ' <span style="color:#ef8f00">Restart needed (read once at start): %s.</span>' % ', '.join(restart)
                if bad:
                    txt += ' <span style="color:#c62828">Failed: %s</span>' % '; '.join(bad)
                self.geo_out.setText(txt)
                self.say('geometry applied: %d of %d' % (okn, len(res)))
                self.geo_read_live(lambda: then(okn, len(res), restart) if then else None)
            self.bg(work, done, lambda e: self.geo_out.setText('<span style="color:#c62828">apply failed: %s</span>' % e))
        self.geo_read_live(go)

    def geo_save(self, auto_confirm=None):
        """Write the edited values into robot_geometry.yaml. auto_confirm (tests): True = accept the dialog without showing it."""
        changes = {k: r.value() for k, r in self.geo_rows.items() if r.dirty()}
        if not changes:
            QtWidgets.QMessageBox.information(self, 'Save to YAML', 'No value differs from the file.') if auto_confirm is None else None
            return None
        path = G.GEOMETRY_FILE
        with open(path, 'r', encoding='utf-8') as f:
            old = f.read()
        try:
            new = G.update_yaml_text(old, changes)
        except KeyError as e:
            QtWidgets.QMessageBox.critical(self, 'Save to YAML', 'Key %s is not in the file.' % e)
            return None
        diff = P.unified_diff(old, new, 'robot_geometry.yaml')
        note = ('This changes <b>%s</b>. Only the numbers of the changed keys are replaced; comments and the rest stay. A copy of the old file is written next to '
                'it as <b>robot_geometry.yaml.bak</b> (and a dated copy in tools/tuning/profiles/backups/). Nothing is written until you press Write.' % path)
        if auto_confirm is None:
            accepted = DiffDialog(self, path, diff, note).exec_() == QtWidgets.QDialog.Accepted
        else:
            accepted = bool(auto_confirm)
        if not accepted:
            return None
        bak = path + '.bak'
        shutil.copyfile(path, bak)
        P.backup_file(path)
        with open(path, 'w', encoding='utf-8') as f:
            f.write(new)
        self.geo_reload()
        hints = []
        if 'wheel_radius' in changes or 'track_width' in changes:
            hints.append('Run "Regenerate Mega header", then flash the Mega.')
        hints.append('Restart the nodes marked orange, and robot_state_publisher for the URDF.')
        self.geo_out.setText('Saved %d values to %s (copy: %s). %s' % (len(changes), path, bak, ' '.join(hints)))
        return diff

    def geo_header(self):
        c = S.cmd('Regenerate firmware geometry header', 'python3 tools/geometry/gen_firmware_geometry.py', needs='tools/geometry/gen_firmware_geometry.py')
        self.run_command(c)

    def geo_tf_check(self):
        script = os.path.join(os.path.expanduser('~'), '.claude', 'skills', 'ros2-troubleshooting', 'scripts', 'check_tf_tree.py')
        if not os.path.exists(script):
            script = os.path.join(REPO_ROOT, '.agents', 'skills', 'ros2-troubleshooting', 'scripts', 'check_tf_tree.py')
        c = S.cmd('TF tree check', 'python3 %s --no-global --sensors lidar_link,imu_link,camera_link' % shlex.quote(script))
        self.run_command(c)



    # ---- running things inside the GUI
    def estop_state_text(self):
        e = self.hub.last('/estop')
        return 'LATCHED (true on /estop)' if (e is not None and e.data) else ('clear (false on /estop)' if e is not None else 'unknown: no /estop message seen')

    def open_calib(self, sid, sub=None):
        self.tabs.setCurrentWidget(self.calib)
        self.calib.select_id(sid)
        if sub and self.calib.sub_combo is not None:
            self.calib.sub_combo.setCurrentText(sub)

    def run_here(self, c):
        """Guided tuning 'Run here': a calibration script opens in the Calibration tab; any other command runs in a log window."""
        if c.get('calib'):
            self.open_calib(c['calib'], c.get('sub'))
            return
        import shlex
        argv = shlex.split(c['command'])
        if c['moves'] and QtWidgets.QMessageBox.warning(
                self, 'The rover will move', 'This command MOVES the rover:\n%s\n\nE-stop state: %s\nIs the area clear? Is your hand on the E-stop?' % (c['command'], self.estop_state_text()),
                QtWidgets.QMessageBox.Ok | QtWidgets.QMessageBox.Cancel) != QtWidgets.QMessageBox.Ok:
            return
        dlg = QtWidgets.QDialog(self)
        dlg.setWindowTitle(c['label'])
        dlg.resize(900, 500)
        v = QtWidgets.QVBoxLayout(dlg)
        pane = RQ.LogPane()
        v.addWidget(pane, 1)
        bar = QtWidgets.QHBoxLayout()
        stop = QtWidgets.QPushButton('Stop')
        st = QtWidgets.QLabel('running')
        bar.addWidget(stop)
        bar.addWidget(st, 1)
        v.addLayout(bar)
        mp = RQ.ManagedProcess(c['label'], argv, 'script', log_file=RUN.log_path('cmd'), parent=dlg)
        self.registry.add(mp)
        mp.output.connect(pane.add)
        mp.finished.connect(lambda code, stopped: st.setText(RUN.exit_text(code, stopped)[0]))
        stop.clicked.connect(mp.stop)
        dlg.finished.connect(lambda _=0: mp.stop())
        mp.start()
        dlg.show()
        self._cmd_dlg = dlg

    def restart_node(self, node):
        """Stop and start a node again with the values of the parameter tabs. Only for nodes that the GUI started itself."""
        mp = self.start_tab.node_procs.get(node)
        if mp is None or not mp.alive():
            if node in self.live_paths:
                QtWidgets.QMessageBox.information(
                    self, 'Restart node', '%s was not started by this GUI (it belongs to a launch file or another terminal).\n\n'
                    'Restart the whole launch on the Start && stop tab: the launch passes its arguments and parameter file, and the other nodes depend on it. '
                    'A single ros2 run would lose them.' % node)
            else:
                QtWidgets.QMessageBox.information(self, 'Restart node', '%s is not running. Use "Start node" on the Start && stop tab.' % node)
            return False
        mp.finished.connect(lambda code, stopped, n=node: QtCore.QTimer.singleShot(500, lambda: self.start_tab.start_node(n)))
        mp.stop()
        self.say('restarting %s with the values of its parameter tab' % node)
        return True

    def closeEvent(self, ev):
        live = self.registry.running()
        if live:
            names = ', '.join(m.title for m in live)
            ans = QtWidgets.QMessageBox.question(
                self, 'Stop what the GUI started?', 'The GUI started: %s.\n\nClosing the GUI stops these processes (their output goes to the GUI, so they cannot run on).\n'
                'To keep a stack running start it from a terminal or a service.\n\nStop them and close?' % names, QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.Cancel)
            if ans != QtWidgets.QMessageBox.Yes:
                ev.ignore()
                return
            self.registry.stop_all()
        ev.accept()

    # ---- light mode, view timers
    def set_light(self, on):
        self.light = bool(on)
        self.view_timer.start(2000 if self.light else 500)
        if self.light:
            self.cam_timer.stop()
        else:
            self.cam_timer.start(200)          # 5 Hz display limit
        self.hub.set_camera(not self.light)
        if hasattr(self, 'cam_view'):
            self.cam_view.note = 'Light mode is on: the camera feed is off. Untick "Light mode" (top right) to see it.' if self.light else 'no frame yet'
            if self.light:
                self.cam_view.qimg = None
                self.cam_view.update()
        self.say('light mode %s' % ('on: camera off, views at 0.5 Hz' if self.light else 'off'))

    def update_views(self):
        cur = self.tabs.currentWidget()
        if cur is self.lidar_view:
            self.lidar_view.update()
        elif cur is self.map_view:
            self.map_view.update()
        elif cur is self.plots_page:
            for pl in self.plots:
                pl.update()
            self._update_plot_numbers()

    def _view_page(self, widget, controls=None):
        page = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(page)
        if controls is not None:
            v.addLayout(controls)
        v.addWidget(widget, 1)
        return page

    def _build_lidar(self):
        self.lidar_view = W.LidarView(self.hub)
        h = QtWidgets.QHBoxLayout()
        h.addWidget(QtWidgets.QLabel('Real data from /scan, /obstacle_list, /dynamic_obstacles and /ultrasonic/*. The footprint, lidar_x and the ultrasonic mounts come from robot_geometry.yaml.'))
        h.addStretch(1)
        b = QtWidgets.QPushButton('Reset view')
        b.clicked.connect(lambda: (setattr(self.lidar_view, 'scale', 55.0), setattr(self.lidar_view, 'center', [0.0, 0.0]), self.lidar_view.update()))
        h.addWidget(b)
        return self._view_page(self.lidar_view, h)

    def _build_map(self):
        self.map_view = W.MapView(self.hub)
        h = QtWidgets.QHBoxLayout()
        h.addWidget(QtWidgets.QLabel('/map, accumulated /lane_tape_points, /pose trail, /target_waypoint, /homing_path, /checkpoint_correction.'))
        h.addStretch(1)
        chk = QtWidgets.QCheckBox('Follow rover')
        chk.setChecked(True)
        chk.toggled.connect(lambda v: (setattr(self.map_view, 'follow', v), self.map_view.update()))
        self.map_follow_chk = chk
        h.addWidget(chk)
        bm = QtWidgets.QPushButton('Show /map area')
        bm.setToolTip('The /map grid is a fixed window (default 20 x 20 m from origin_x / origin_y). Centre the view on it.')
        bm.clicked.connect(lambda: (self.map_follow_chk.setChecked(False), self.map_view.show_map_area()))
        h.addWidget(bm)
        b = QtWidgets.QPushButton('Clear trail and tape')
        b.clicked.connect(lambda: (self.hub.trail.pts.clear(), self.hub.tape.cells.clear(), self.hub.waypoints.clear(), self.hub.checkpoints.clear(), self.map_view.update()))
        h.addWidget(b)
        return self._view_page(self.map_view, h)

    def _build_plots(self):
        H = self.hub.series
        specs = [('Linear speed', 'm/s', [('cmd_vel v', '#1565c0', H['cmd_v']), ('odom v', '#2e7d32', H['odom_v']), ('vo_speed x', '#ef6c00', H['vo_x'])]),
                 ('Turn rate', 'rad/s', [('cmd_vel w', '#1565c0', H['cmd_w']), ('odom w', '#2e7d32', H['odom_w'])]),
                 ('Flow quality', '0 to 1', [('vo_speed z', '#6a1b9a', H['vo_q'])]),
                 ('IMU yaw', 'deg', [('yaw', '#c62828', H['yaw'])]),
                 ('Position (/pose)', 'm', [('x', '#1565c0', H['x']), ('y', '#2e7d32', H['y'])]),
                 ('Slip ratio', '', [('slip', '#c62828', H['slip'])]),
                 ('Battery', 'V', [('battery', '#6d4c41', H['batt'])])]
        page = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(page)
        self.plot_nums = QtWidgets.QLabel('')
        self.plot_nums.setTextFormat(QtCore.Qt.RichText)
        v.addWidget(self.plot_nums)
        grid = QtWidgets.QGridLayout()
        self.plots = []
        for i, (t, u, ser) in enumerate(specs):
            pl = W.TimePlot(t, u, ser)
            self.plots.append(pl)
            grid.addWidget(pl, i // 2, i % 2)
        v.addLayout(grid, 1)
        v.addWidget(QtWidgets.QLabel('Last 60 s, real time of arrival. cmd_vel = commanded, odom = /odometry/filtered_own twist, vo_speed = flow sensor.'))
        self.plots_page = page
        return page

    def _update_plot_numbers(self):
        H = self.hub.series
        def f(k, fmt='%.3f'):
            v = H[k].last()
            return '-' if v is None else fmt % v
        self.plot_nums.setText('<b>Now</b> &nbsp; cmd v %s m/s, w %s rad/s &nbsp; odom v %s m/s, w %s rad/s &nbsp; flow x %s m/s, quality %s &nbsp; yaw %s deg &nbsp; '
                               'x %s y %s m &nbsp; slip %s &nbsp; battery %s V' % (f('cmd_v'), f('cmd_w'), f('odom_v'), f('odom_w'), f('vo_x'), f('vo_q', '%.2f'),
                                                                                    f('yaw', '%.1f'), f('x', '%.2f'), f('y', '%.2f'), f('slip'), f('batt', '%.2f')))

    # ---- topics tab
    def _build_topics(self):
        w = QtWidgets.QWidget()
        self.topics_page = w
        v = QtWidgets.QVBoxLayout(w)
        h = QtWidgets.QHBoxLayout()
        b1 = QtWidgets.QPushButton('Refresh list')
        b1.clicked.connect(self.refresh_topics)
        b2 = QtWidgets.QPushButton('Measure rate and bandwidth (3 s)')
        b2.setToolTip('Subscribes raw to every listed topic for 3 s (not the camera images unless ticked) and shows Hz and bytes per second.')
        b2.clicked.connect(self.measure_topics)
        self.topic_img_chk = QtWidgets.QCheckBox('include image topics')
        self.topic_pause = QtWidgets.QPushButton('Pause values')
        self.topic_pause.setCheckable(True)
        self.topic_filter = QtWidgets.QLineEdit()
        self.topic_filter.setPlaceholderText('filter')
        self.topic_filter.textChanged.connect(self._filter_topics)
        for x in (b1, b2, self.topic_img_chk, self.topic_pause):
            h.addWidget(x)
        h.addWidget(self.topic_filter, 1)
        v.addLayout(h)
        split = QtWidgets.QSplitter(QtCore.Qt.Horizontal)
        self.topic_table = QtWidgets.QTableWidget(0, 6)
        self.topic_table.setHorizontalHeaderLabels(['Topic', 'Type', 'Pubs', 'Subs', 'Hz', 'Bandwidth'])
        self.topic_table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.topic_table.setSelectionBehavior(QtWidgets.QAbstractItemView.SelectRows)
        self.topic_table.setColumnWidth(0, 230)
        self.topic_table.setColumnWidth(1, 230)
        for c in (2, 3, 4):
            self.topic_table.setColumnWidth(c, 50)
        self.topic_table.itemSelectionChanged.connect(self.select_topic)
        split.addWidget(self.topic_table)
        right = QtWidgets.QWidget()
        rv = QtWidgets.QVBoxLayout(right)
        self.topic_title = QtWidgets.QLabel('Click a topic to see its latest message.')
        rv.addWidget(self.topic_title)
        self.topic_tree = QtWidgets.QTreeWidget()
        self.topic_tree.setColumnCount(3)
        self.topic_tree.setHeaderLabels(['Field', 'Type', 'Value'])
        self.topic_tree.setColumnWidth(0, 220)
        self.topic_tree.setColumnWidth(1, 200)
        rv.addWidget(self.topic_tree, 1)
        split.addWidget(right)
        split.setSizes([620, 700])
        v.addWidget(split, 1)
        self.topic_rows = {}
        self.topic_types_cache = {}
        self.topic_sel = None
        self.topic_mon = None
        self._tree_key = None
        self.refresh_topics()
        return w

    def refresh_topics(self):
        def work():
            types = self.backend.topic_types()
            out = {}
            for t, ty in types.items():
                out[t] = (ty, self.backend.topic_counts(t))
            return out
        self.bg(work, self._on_topics, lambda e: self.say('cannot list topics: %s' % e))

    def _on_topics(self, info):
        self.topic_types_cache = {t: v[0] for t, v in info.items()}
        names = sorted(info)
        old = {t: (self.topic_table.item(r, 4).text() if self.topic_table.item(r, 4) else '', self.topic_table.item(r, 5).text() if self.topic_table.item(r, 5) else '')
               for t, r in self.topic_rows.items()}
        self.topic_table.setRowCount(len(names))
        self.topic_rows = {}
        for r, t in enumerate(names):
            ty, (np_, ns_) = info[t]
            rate = old.get(t, ('', ''))
            for c, txt in enumerate([t, ', '.join(ty), str(np_), str(ns_), rate[0], rate[1]]):
                self.topic_table.setItem(r, c, QtWidgets.QTableWidgetItem(txt))
            self.topic_rows[t] = r
        self._filter_topics()
        if self.topic_sel in self.topic_rows:
            self.topic_table.blockSignals(True)
            self.topic_table.selectRow(self.topic_rows[self.topic_sel])
            self.topic_table.blockSignals(False)

    def _filter_topics(self, *_):
        f = self.topic_filter.text().strip().lower()
        for t, r in self.topic_rows.items():
            self.topic_table.setRowHidden(r, bool(f) and f not in t.lower())

    def measure_topics(self):
        import importlib
        items = []
        for t, ty in self.topic_types_cache.items():
            if not ty or (not self.topic_img_chk.isChecked() and ty[0] == 'sensor_msgs/msg/Image'):
                continue
            try:
                from rosidl_runtime_py.utilities import get_message
                items.append((t, get_message(ty[0])))
            except Exception:      # noqa: BLE001
                pass
        self.say('measuring %d topics for 3 s ...' % len(items))

        def done(res):
            for t, (hz, bps) in res.items():
                r = self.topic_rows.get(t)
                if r is not None:
                    self.topic_table.item(r, 4).setText(V.fmt_rate(hz))
                    self.topic_table.item(r, 5).setText(V.fmt_bw(bps))
            self.say('measured %d topics' % len(res))
        self.bg(lambda: self.backend.measure_topics(items, 3.0), done, lambda e: self.say('measure failed: %s' % e))

    def select_topic(self):
        rows = self.topic_table.selectionModel().selectedRows()
        if not rows:
            return
        t = self.topic_table.item(rows[0].row(), 0).text()
        if t == self.topic_sel:
            return
        self.topic_sel = t
        self._tree_key = None
        if self.topic_mon is not None and self.topic_mon.topic not in self.hub.mons and self.topic_mon.topic not in [m[1] for m in self.mon]:
            self.topic_mon.close()
            self.backend.monitors.pop(self.topic_mon.topic, None)
        self.topic_mon = None
        self.topic_tree.clear()
        ty = self.topic_types_cache.get(t, [])
        if not ty:
            self.topic_title.setText('%s: type unknown' % t)
            return
        try:
            from rosidl_runtime_py.utilities import get_message
            cls = get_message(ty[0])
        except Exception as e:      # noqa: BLE001
            self.topic_title.setText('%s (%s): cannot load the message type: %s. Is install/setup.bash sourced?' % (t, ty[0], e))
            return
        self.topic_title.setText('%s   (%s)   waiting for a message ...' % (t, ty[0]))
        self.topic_mon = self.backend.add_monitor(t, cls)
        self.bg(self.topic_mon.refresh_qos)

    def update_topic_tree(self):
        mon = self.topic_mon
        if mon is None or self.topic_pause.isChecked() or self.tabs.currentWidget() is not self.topics_page:
            return
        if mon.last is None:
            return
        if self._tree_key == mon.count:
            return
        self._tree_key = mon.count
        tree = V.msg_to_tree(mon.last, name=mon.topic)
        self.topic_title.setText('%s   (%s)   %.1f Hz, %d messages, QoS %s' % (mon.topic, ', '.join(self.topic_types_cache.get(mon.topic, [])), mon.rate_hz(), mon.count, mon.qos_text))
        self._fill_tree(tree)

    def _fill_tree(self, tree):
        expanded = set()

        def collect(item, path):
            for i in range(item.childCount()):
                c = item.child(i)
                pth = path + '/' + c.text(0)
                if c.isExpanded():
                    expanded.add(pth)
                collect(c, pth)
        collect(self.topic_tree.invisibleRootItem(), '')
        first = self.topic_tree.topLevelItemCount() == 0
        self.topic_tree.clear()

        def add(parent, node, path):
            it = QtWidgets.QTreeWidgetItem([node['name'], node['type'], node['value']])
            parent.addChild(it) if parent is not None else self.topic_tree.addTopLevelItem(it)
            pth = path + '/' + node['name']
            for c in node['children']:
                add(it, c, pth)
            if pth in expanded or (first and path.count('/') < 3):
                it.setExpanded(True)
        add(None, tree, '')
        if first:
            self.topic_tree.topLevelItem(0).setExpanded(True)

    # ---- camera tab
    def _build_camera(self):
        self.cam_view = W.CameraView(self.hub)
        h = QtWidgets.QHBoxLayout()
        chk = QtWidgets.QCheckBox('Overlays from /lane_offset_v2 and /payload_target')
        chk.setChecked(True)
        chk.toggled.connect(lambda v: setattr(self.hub, 'show_overlay', v))
        h.addWidget(chk)
        self.cam_info = QtWidgets.QLabel('')
        h.addWidget(self.cam_info, 1)
        return self._view_page(self.cam_view, h)

    def _build_camera_down(self):
        self.cam_down_view = W.CameraView(self.hub, down=True)
        h = QtWidgets.QHBoxLayout()
        h.addWidget(QtWidgets.QLabel('Downward front camera (tape / lane). Magenta line: lane centre from /lane_offset_v2, drawn with the down camera geometry.'))
        self.cam_down_info = QtWidgets.QLabel('')
        h.addWidget(self.cam_down_info, 1)
        return self._view_page(self.cam_down_view, h)

    def update_camera(self):
        if self.light:
            return
        if self.tabs.currentWidget() is self.cam_view.parentWidget():
            self._cam_tick = getattr(self, '_cam_tick', 0) + 1
            if self._cam_tick % 10 == 1:
                self.hub.pick_camera()
            self._show_camera(self.cam_view, self.cam_info, self.hub.camera_topic(), '/camera/image_annotated/compressed, /camera/image_annotated, /camera/image_raw', False)
        elif self.tabs.currentWidget() is self.cam_down_view.parentWidget():
            self._cam_down_tick = getattr(self, '_cam_down_tick', 0) + 1
            if self._cam_down_tick % 10 == 1:
                self.hub.pick_camera_down()
            self._show_camera(self.cam_down_view, self.cam_down_info, self.hub.camera_down_topic(), '/camera_down/image_raw/compressed, /camera_down/image_raw', True)

    def _show_camera(self, view, info, topic, looking_for, down):
        msg = self.hub.last(topic)
        if msg is None:
            view.note = 'no frame on %s yet (looking for %s)' % (topic, looking_for)
            view.update()
            return
        hz = self.hub.rate(topic)
        bps = hz * len(msg.data)
        if topic.endswith('/compressed'):
            qi = QtGui.QImage()
            if not qi.loadFromData(bytes(msg.data)):
                view.note = 'cannot decode the %s image (format %s)' % (topic, msg.format)
                view.update()
                return
            note = '%s: %d x %d JPEG, %.1f Hz in, shown at most 5 Hz, about %s on the wire' % (topic, qi.width(), qi.height(), hz, V.fmt_bw(bps))
            view.set_qimage(qi.convertToFormat(QtGui.QImage.Format_RGB888), note)
        else:
            try:
                rgb = V.image_to_rgb(msg.encoding, msg.width, msg.height, msg.step, msg.data)
            except ValueError as e:
                view.note = str(e)
                view.update()
                return
            note = '%s: %d x %d %s, %.1f Hz in, shown at most 5 Hz, about %s on the wire (raw, uncompressed)' % (topic, msg.width, msg.height, msg.encoding, hz, V.fmt_bw(bps))
            if topic == '/camera/image_raw':
                note += '. /camera/image_annotated has no publisher (camera_node publish_debug_image off or node not running): no sign / QR / lane drawing.'
            if topic == '/camera_down/image_raw':
                note += '. Start the launch with compress_camera:=true for the JPEG copy (much less Wi-Fi traffic).'
            view.set_frame(rgb, note)
        info.setText(note)

    # ---- connection check
    def check_connection(self):
        def work():
            paths = self.backend.node_paths()
            return paths
        def done(paths):
            names = {p.split('/')[-1] for p in paths}
            missing = [n for n in C.EXPECTED_NODES if n not in names]
            lines = ['ROS_DOMAIN_ID = %s' % os.environ.get('ROS_DOMAIN_ID', '0 (not set)'),
                     'ROS_AUTOMATIC_DISCOVERY_RANGE = %s' % os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE', 'not set (default SUBNET)'),
                     'ROS_STATIC_PEERS = %s' % os.environ.get('ROS_STATIC_PEERS', 'not set'),
                     '%d nodes found: %s' % (len(paths), ', '.join(sorted(names)) or 'none'),
                     ('All %d expected nodes are up.' % len(C.EXPECTED_NODES)) if not missing else 'Missing expected nodes: %s' % ', '.join(missing)]
            if not paths:
                lines.append('No node at all: check the domain id on both computers, then the network (docs/bringup/TUNING_GUI.md, Troubleshooting).')
            self.conn_out.setPlainText('\n'.join(lines))
        self.bg(work, done, lambda e: self.conn_out.setPlainText('check failed: %s' % e))

    # ---- monitor tab
    def _build_monitor(self):
        w = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(w)
        v.addWidget(QtWidgets.QLabel('Green = rate at 90 percent of the expected value or more. Amber = 50 to 90 percent. Red = slower, no data or no publisher. '
                                     'Expected rates: CLAUDE.md section 3. The GUI subscribes only.'))
        self.mon_table = QtWidgets.QTableWidget(len(MONITOR_TOPICS), 8)
        self.mon_table.setHorizontalHeaderLabels(['Topic', 'Type', 'Expected', 'Rate (Hz)', 'Latest value', 'Age (s)', 'QoS / pubs', 'State'])
        self.mon_table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.mon_table.horizontalHeader().setStretchLastSection(True)
        for c, wd in enumerate([150, 280, 140, 80, 380, 60, 170]):
            self.mon_table.setColumnWidth(c, wd)
        v.addWidget(self.mon_table, 1)
        return w

    def _setup_monitor(self):
        import importlib
        self.mon = []
        for i, (topic, typ, lo, hi, fmt, note) in enumerate(MONITOR_TOPICS):
            pkg, _, name = typ.split('/')
            try:
                cls = getattr(importlib.import_module(pkg + '.msg'), name)
                mon = self.backend.add_monitor(topic, cls)
                err = ''
            except Exception as e:      # noqa: BLE001
                mon, err = None, 'cannot import %s (%s). Source install/setup.bash.' % (typ, e)
            self.mon.append((mon, topic, lo, hi, fmt, note, err))
            exp = 'event' if lo is None and topic != '/vo_speed' else ('%g Hz' % lo if lo == hi and lo else ('%g to %g Hz' % (lo, hi) if lo else 'quality >= 0.3'))
            for c, t in enumerate([topic, typ, exp]):
                self.mon_table.setItem(i, c, QtWidgets.QTableWidgetItem(t))
            self.mon_table.item(i, 2).setToolTip(note)

    def _refresh_qos(self):
        def work():
            for mon in list(self.backend.monitors.values()):
                mon.refresh_qos()
        self.bg(work)

    def update_monitor(self):
        for i, (mon, topic, lo, hi, fmt, note, err) in enumerate(self.mon):
            if mon is None:
                self._cell(i, 7, err, GREY)
                continue
            hz, last = mon.rate_hz(), mon.last
            state, why = monitor_state(topic, lo, hz, last, mon.pubs)
            self._cell(i, 3, '%.1f' % hz if (lo is not None or topic == '/vo_speed') else ('%.1f' % hz if hz else '-'))
            try:
                self._cell(i, 4, fmt(last) if last is not None else '-')
            except Exception as e:      # noqa: BLE001
                self._cell(i, 4, 'format error: %s' % e)
            a = mon.age()
            self._cell(i, 5, '-' if a is None else '%.1f' % a)
            self._cell(i, 6, '%s, %d pub' % (mon.qos_text or '-', mon.pubs))
            self._cell(i, 7, why, {'green': GREEN, 'amber': AMBER, 'red': RED, 'grey': GREY}[state])
            if topic == '/estop' and last is not None:
                self.estop_lbl.setText('E-stop on /estop: %s' % ('LATCHED' if last.data else 'clear'))
                self.estop_lbl.setStyleSheet('color:#c62828; font-weight:bold;' if last.data else 'color:#2e7d32; font-weight:bold;')

    def _cell(self, r, c, text, color=None):
        it = self.mon_table.item(r, c)
        if it is None:
            it = QtWidgets.QTableWidgetItem()
            self.mon_table.setItem(r, c, it)
        if it.text() != text:
            it.setText(text)
        if color:
            it.setBackground(QtGui.QColor(color))
            it.setForeground(QtGui.QColor('white'))

    # ---- guided tab
    def _build_guided(self):
        w = QtWidgets.QWidget()
        h = QtWidgets.QHBoxLayout(w)
        left = QtWidgets.QVBoxLayout()
        self.step_list = QtWidgets.QListWidget()
        self.step_list.setMaximumWidth(330)
        for s in S.STEPS:
            it = QtWidgets.QListWidgetItem('%s  %s' % (s['id'], s['title']))
            it.setFlags(it.flags() | QtCore.Qt.ItemIsUserCheckable)
            it.setCheckState(QtCore.Qt.Unchecked)
            it.setData(QtCore.Qt.UserRole, s['id'])
            self.step_list.addItem(it)
        self.step_list.currentRowChanged.connect(self.show_step)
        self.step_list.itemChanged.connect(self.save_progress)
        left.addWidget(QtWidgets.QLabel('Steps of REAL_ROVER_TUNING_GUIDE.md. Tick a step when it is done.'))
        left.addWidget(self.step_list, 1)
        self.progress_lbl = QtWidgets.QLabel('')
        left.addWidget(self.progress_lbl)
        h.addLayout(left)
        self.step_area = QtWidgets.QScrollArea()
        self.step_area.setWidgetResizable(True)
        h.addWidget(self.step_area, 1)
        self.step_list.setCurrentRow(0)
        return w

    def show_step(self, row):
        if row < 0:
            return
        s = S.STEPS[row]
        inner = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(inner)
        t = QtWidgets.QLabel('<h2>Step %s: %s</h2>' % (s['id'], s['title']))
        v.addWidget(t)
        todo = QtWidgets.QLabel(s['todo'])
        todo.setWordWrap(True)
        v.addWidget(todo)
        v.addWidget(QtWidgets.QLabel('Full text: docs/REAL_ROVER_TUNING_GUIDE.md, section %s' % s['guide']))
        if s['params']:
            v.addWidget(QtWidgets.QLabel('<b>Parameters of this step</b> (click to jump to them):'))
            flow = QtWidgets.QGridLayout()
            for i, (node, name) in enumerate(s['params']):
                b = QtWidgets.QPushButton('%s: %s' % (node.replace('_node', ''), name))
                b.setToolTip(C.CATALOG_BY_KEY[(node, name)].desc)
                b.clicked.connect(lambda _=False, n=node, m=name: self.jump_to(n, m))
                flow.addWidget(b, i // 3, i % 3)
            v.addLayout(flow)
        if s['commands']:
            v.addWidget(QtWidgets.QLabel('<b>Scripts and commands</b> (Run here = runs inside the GUI with live output; the rover MOVES where marked):'))
            for c in s['commands']:
                ok = S.command_available(c)
                line = QtWidgets.QHBoxLayout()
                lab = QtWidgets.QLabel(c['label'] + ('  [MOVES THE ROVER]' if c['moves'] else ''))
                lab.setMinimumWidth(300)
                if c['moves']:
                    lab.setStyleSheet('color:#c62828; font-weight:bold;')
                cmd = QtWidgets.QLineEdit(c['command'])
                cmd.setReadOnly(True)
                cmd.setCursorPosition(0)
                cmd.setFont(QtGui.QFont('monospace'))
                run = QtWidgets.QPushButton('Run here')
                cp = QtWidgets.QPushButton('Copy')
                run.setEnabled(ok)
                if not ok:
                    run.setToolTip('Script not found: %s (it exists only on another branch)' % c['needs'])
                    cmd.setText(c['command'] + '   [script not found in this checkout]')
                run.clicked.connect(lambda _=False, c=c: self.run_here(c))
                cp.clicked.connect(lambda _=False, c=c: QtWidgets.QApplication.clipboard().setText(c['command']))
                line.addWidget(lab)
                line.addWidget(cmd, 1)
                line.addWidget(run)
                line.addWidget(cp)
                v.addLayout(line)
        v.addStretch(1)
        self.step_area.setWidget(inner)

    def run_command(self, c):
        if c['moves'] and QtWidgets.QMessageBox.warning(
                self, 'The rover will move', 'This command MOVES the rover.\n\n%s\n\nIs the area clear? Is your hand on the E-stop?' % c['command'],
                QtWidgets.QMessageBox.Ok | QtWidgets.QMessageBox.Cancel) != QtWidgets.QMessageBox.Ok:
            return
        ok, why = run_in_terminal(c['command'])
        self.say('started in a terminal: %s' % c['command'] if ok else why)
        if not ok:
            QtWidgets.QMessageBox.information(self, 'No terminal found', why + '\n\nRun this command by hand:\n\n' + c['command'])

    def load_progress(self):
        done = []
        if os.path.exists(self.profile_path):
            try:
                _, meta = P.load_profile(self.profile_path)
                done = [str(x) for x in meta.get('steps_done', [])]
            except (OSError, ValueError, Exception) as e:      # noqa: BLE001
                self.say('cannot read progress from %s: %s' % (self.profile_path, e))
        self.step_list.blockSignals(True)
        for i in range(self.step_list.count()):
            it = self.step_list.item(i)
            it.setCheckState(QtCore.Qt.Checked if it.data(QtCore.Qt.UserRole) in done else QtCore.Qt.Unchecked)
        self.step_list.blockSignals(False)
        self._update_progress_label()

    def _done_steps(self):
        return [self.step_list.item(i).data(QtCore.Qt.UserRole) for i in range(self.step_list.count())
                if self.step_list.item(i).checkState() == QtCore.Qt.Checked]

    def _update_progress_label(self):
        self.progress_lbl.setText('%d of %d steps done. Saved in %s' % (len(self._done_steps()), len(S.STEPS), self.profile_path))

    def save_progress(self, *_):
        try:
            P.update_meta(self.profile_path, steps_done=self._done_steps())
        except (OSError, ValueError) as e:
            self.say('cannot save progress: %s' % e)
        self._update_progress_label()

    # ---- profiles tab
    def _build_profiles(self):
        w = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(w)
        h = QtWidgets.QHBoxLayout()
        h.addWidget(QtWidgets.QLabel('Profile file:'))
        self.profile_edit = QtWidgets.QLineEdit(self.profile_path)
        self.profile_edit.editingFinished.connect(self._profile_edited)
        h.addWidget(self.profile_edit, 1)
        b = QtWidgets.QPushButton('Browse ...')
        b.clicked.connect(self.browse_profile)
        h.addWidget(b)
        v.addLayout(h)
        v.addWidget(QtWidgets.QLabel('A profile is a ROS 2 parameter file (node: ros__parameters: ...). The tick marks of the guided checklist are saved in the '
                                     'same file. Default folder: tools/tuning/profiles/ (git-ignored).'))
        h2 = QtWidgets.QHBoxLayout()
        for text, fn, tip in [
                ('Save live values to profile', self.save_live_profile, 'Read every node, then write all values to the profile file.'),
                ('Load profile and apply', self.load_apply_profile, 'Send every value of the file to the running nodes.'),
                ('Diff profile vs live', self.diff_profile, 'Show what differs between the file and the running nodes.'),
                ('Export to config ...', self.export_config, 'Show a diff of src/igvc_bringup/config/rover_params.yaml and ask before writing.')]:
            btn = QtWidgets.QPushButton(text)
            btn.setToolTip(tip)
            btn.clicked.connect(fn)
            h2.addWidget(btn)
        v.addLayout(h2)
        self.profile_out = QtWidgets.QPlainTextEdit()
        self.profile_out.setReadOnly(True)
        self.profile_out.setFont(QtGui.QFont('monospace'))
        v.addWidget(self.profile_out, 1)
        return w

    def _profile_edited(self):
        self.profile_path = os.path.abspath(os.path.expanduser(self.profile_edit.text()))
        self.load_progress()

    def browse_profile(self):
        os.makedirs(P.PROFILE_DIR, exist_ok=True)
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, 'Profile file', self.profile_path, 'YAML (*.yaml *.yml)', options=QtWidgets.QFileDialog.DontConfirmOverwrite)
        if path:
            self.profile_edit.setText(path)
            self._profile_edited()

    def save_live_profile(self, then=None):
        def go():
            snap = self.live_snapshot()
            n = sum(len(v) for v in snap.values())
            if n == 0:
                self.profile_out.setPlainText('Nothing to save: no node is online.')
                if then:
                    then(False)
                return
            _, old_meta = ({}, {})
            if os.path.exists(self.profile_path):
                try:
                    _, old_meta = P.load_profile(self.profile_path)
                except Exception:      # noqa: BLE001
                    old_meta = {}
            old_meta['steps_done'] = self._done_steps()
            old_meta['saved'] = time.strftime('%Y-%m-%d %H:%M:%S')
            P.save_profile(self.profile_path, snap, old_meta)
            self.profile_out.setPlainText('Saved %d values of %d nodes to\n%s' % (n, len(snap), self.profile_path))
            self.say('profile saved: %s' % self.profile_path)
            if then:
                then(True)
        self.read_all(go)

    def load_apply_profile(self, then=None):
        try:
            params, _ = P.load_profile(self.profile_path)
        except (OSError, ValueError, Exception) as e:      # noqa: BLE001
            self.profile_out.setPlainText('Cannot load %s\n%s' % (self.profile_path, e))
            if then:
                then(0, 0, [])
            return
        jobs, skipped = [], []
        for node, vals in params.items():
            for name, val in vals.items():
                r = self.row(node, name)
                if r is None or r.state != 'ok' or isinstance(val, (list, dict)):
                    skipped.append('%s / %s' % (node, name))
                else:
                    jobs.append((r, val))
        results = []
        pending = {'n': len(jobs)}

        def finish():
            ok = sum(1 for _, o, _w in results if o)
            txt = 'Applied %d of %d values from %s\n' % (ok, len(jobs), self.profile_path)
            for name, o, why in results:
                if not o:
                    txt += '  FAILED %s: %s\n' % (name, why)
            if skipped:
                txt += 'Skipped (node offline, not in the GUI catalogue, or not on the node): %d\n  ' % len(skipped) + '\n  '.join(skipped[:40])
            self.profile_out.setPlainText(txt)
            if then:
                then(ok, len(jobs), skipped)

        if not jobs:
            finish()
            return
        for r, val in jobs:
            def cb(ok, why, v, r=r):
                results.append(('%s / %s' % (r.p.node, r.p.name), ok, why))
                pending['n'] -= 1
                if pending['n'] == 0:
                    finish()
            self.set_param(r, val, cb)

    def diff_profile(self, then=None):
        try:
            params, _ = P.load_profile(self.profile_path)
        except (OSError, ValueError, Exception) as e:      # noqa: BLE001
            self.profile_out.setPlainText('Cannot load %s\n%s' % (self.profile_path, e))
            if then:
                then(None)
            return

        def go():
            snap = self.live_snapshot()
            live = {n: {k: v for k, v in snap.get(n, {}).items() if k in params[n]} for n in params}
            rows = P.diff_params(params, live)
            self.profile_out.setPlainText('Profile %s against the live values\n\n%s' % (self.profile_path, P.format_diff(rows, 'profile', 'live')))
            if then:
                then(rows)
        self.read_all(go)

    def export_config(self):
        def go():
            new = {}
            for node, boxes in self.boxes.items():
                for b in boxes:
                    for r in b.rows:
                        if r.state == 'ok':
                            base, _ = r.baseline()
                            if not P.values_equal(base, r.live):
                                new.setdefault(node, {})[r.p.name] = r.live
            cfg = P.CONFIG_FILE
            if not new:
                QtWidgets.QMessageBox.information(self, 'Export to config', 'Every live value equals the config file or the code default. Nothing to export.')
                return
            try:
                with open(cfg, 'r', encoding='utf-8') as f:
                    old = f.read()
                text = P.export_to_config_text(old, new)
            except (OSError, ValueError) as e:
                QtWidgets.QMessageBox.critical(self, 'Export to config', str(e))
                return
            diff = P.unified_diff(old, text)
            dlg = DiffDialog(self, cfg, diff)
            if dlg.exec_() == QtWidgets.QDialog.Accepted:
                bak = P.backup_file(cfg)
                with open(cfg, 'w', encoding='utf-8') as f:
                    f.write(text)
                self.profile_out.setPlainText('Wrote %s\nBackup of the old file: %s\nRebuild is not needed with --symlink-install; restart the nodes.' % (cfg, bak))
        self.read_all(go)


class GeometryView(QtWidgets.QWidget):
    """Top view or side view of the chassis outline with the wheels and the sensor mounts (REP 103: x forward, y left, z up)."""

    def __init__(self, mode, getter):
        super().__init__()
        self.mode, self.get = mode, getter
        self.setMinimumSize(520, 460)
        self.setMaximumSize(600, 520)

    def paintEvent(self, ev):
        v = self.get
        p = QtGui.QPainter(self)
        p.setRenderHint(QtGui.QPainter.Antialiasing)
        p.fillRect(self.rect(), QtGui.QColor('#fafafa'))
        top = self.mode == 'top'
        fl, fw = v('footprint_length'), v('footprint_width')
        W, H = self.width(), self.height()
        if top:
            ext_x, ext_y = max(fw, 2 * abs(v('camera_y')) + 0.3) / 2 + 0.25, max(fl / 2, abs(v('lidar_x')), abs(v('camera_x'))) + 0.35
            sc = min((W - 20) / (2 * ext_x), (H - 30) / (2 * ext_y))
            ox, oy = W / 2.0, H / 2.0 + 8
            def pt(x, y):      # base_link x forward -> up, y left -> left
                return QtCore.QPointF(ox - y * sc, oy - x * sc)
        else:
            xl = max(fl / 2, abs(v('lidar_x')), abs(v('camera_x'))) + 0.3
            zh = max(v('chassis_height') + v('wheel_radius'), v('camera_z'), v('arm_base_z')) + 0.15
            sc = min((W - 20) / (2 * xl), (H - 40) / (zh + 0.1))
            ox, oy = W / 2.0, H - 30
            def pt(x, z):      # x forward -> right, z up
                return QtCore.QPointF(ox + x * sc, oy - z * sc)
        pen_dash = QtGui.QPen(QtGui.QColor('#999'), 1, QtCore.Qt.DashLine)
        wr, ww, tw, wb = v('wheel_radius'), v('wheel_width'), v('track_width'), v('wheelbase')
        cl, cw, chh = v('chassis_length'), v('chassis_width'), v('chassis_height')

        def rect(a, b, c, d):
            return QtCore.QRectF(pt(a, b), pt(c, d)).normalized()
        if top:
            p.setPen(pen_dash)
            p.drawRect(rect(fl / 2, fw / 2, -fl / 2, -fw / 2))
            p.setPen(QtGui.QPen(QtGui.QColor('#555'), 1.5))
            p.setBrush(QtGui.QColor('#cfd8dc'))
            p.drawRect(rect(cl / 2, cw / 2, -cl / 2, -cw / 2))
            p.setBrush(QtGui.QColor('#424242'))
            for x in (wb / 2, 0.0, -wb / 2):
                for sy in (1, -1):
                    p.drawRect(rect(x + wr, sy * tw / 2 + ww / 2, x - wr, sy * tw / 2 - ww / 2))
        else:
            p.setPen(QtGui.QPen(QtGui.QColor('#444'), 2))
            p.drawLine(pt(-xl, 0), pt(xl, 0))
            p.setPen(QtGui.QPen(QtGui.QColor('#555'), 1.5))
            p.setBrush(QtGui.QColor('#cfd8dc'))
            p.drawRect(rect(cl / 2, wr + chh, -cl / 2, wr))
            p.setBrush(QtGui.QColor('#424242'))
            for x in (wb / 2, 0.0, -wb / 2):
                c = pt(x, wr)
                p.drawEllipse(c, wr * sc, wr * sc)
        # base_link axes
        p.setPen(QtGui.QPen(QtGui.QColor('#c62828'), 2))
        o = pt(0, 0)
        p.drawLine(o, pt(0.15, 0) if top else pt(0.15, 0))
        p.setPen(QtGui.QPen(QtGui.QColor('#2e7d32'), 2))
        p.drawLine(o, pt(0, 0.15) if top else pt(0, 0.15))
        p.setPen(QtGui.QColor('#333'))

        def mark(name, x, a, color, shape, dy=4):
            q = pt(x, a)
            p.setPen(QtGui.QPen(QtGui.QColor(color), 2))
            p.setBrush(QtGui.QColor(color))
            r = 6
            if shape == 'circle':
                p.drawEllipse(q, r, r)
            elif shape == 'square':
                p.drawRect(QtCore.QRectF(q.x() - r, q.y() - r, 2 * r, 2 * r))
            else:
                p.drawPolygon(QtGui.QPolygonF([q + QtCore.QPointF(0, -r - 2), q + QtCore.QPointF(-r, r), q + QtCore.QPointF(r, r)]))
            p.setPen(QtGui.QColor(color))
            p.drawText(q + QtCore.QPointF(9, dy), name)
            return q
        if top:
            # camera field of view wedge and LiDAR zero direction
            cx, cy, cyaw, hf = v('camera_x'), v('camera_y'), v('camera_yaw'), v('camera_hfov')
            for sgn in (1, -1):
                a = cyaw + sgn * hf / 2
                p.setPen(QtGui.QPen(QtGui.QColor('#1565c0'), 1, QtCore.Qt.DotLine))
                p.drawLine(pt(cx, cy), pt(cx + 0.4 * math.cos(a), cy + 0.4 * math.sin(a)))
            mark('camera', cx, cy, '#1565c0', 'tri', 4)
            lx, ly, lyaw = v('lidar_x'), v('lidar_y'), v('lidar_yaw')
            mark('lidar', lx, ly, '#ef6c00', 'circle', -8)
            p.setPen(QtGui.QPen(QtGui.QColor('#ef6c00'), 2))
            p.drawLine(pt(lx, ly), pt(lx + 0.15 * math.cos(lyaw), ly + 0.15 * math.sin(lyaw)))
            mark('imu', v('imu_x'), v('imu_y'), '#6a1b9a', 'square')
            mark('arm base', v('arm_base_x'), 0.0, '#00695c', 'tri', 16)
            p.setPen(QtGui.QColor('#555'))
            p.drawText(8, 16, 'TOP VIEW  (front = up, left = left)')
            p.drawText(8, H - 24, 'dashed = footprint %.3f x %.3f m' % (fl, fw))
            p.drawText(8, H - 8, 'base_link axes: x red, y green. Wheels: front, middle, rear axle.')
        else:
            cx, cz, cp = v('camera_x'), v('camera_z'), v('camera_pitch')
            q = mark('camera', cx, cz, '#1565c0', 'tri', -6)
            p.setPen(QtGui.QPen(QtGui.QColor('#1565c0'), 1, QtCore.Qt.DotLine))
            p.drawLine(q, pt(cx + 0.8 * math.cos(cp), cz - 0.8 * math.sin(cp)))      # + pitch = nose down
            mark('lidar', v('lidar_x'), v('lidar_z'), '#ef6c00', 'circle', 18)
            mark('imu', v('imu_x'), v('imu_z'), '#6a1b9a', 'square')
            mark('arm base', v('arm_base_x'), v('arm_base_z'), '#00695c', 'tri', 16)
            p.setPen(QtGui.QColor('#555'))
            p.drawText(8, 16, 'SIDE VIEW  (front = right, up = up)')
            p.drawText(8, H - 4, 'base_link axes: x red, z green. Camera line = optical axis, nose down by pitch.')
        p.end()


class GeoRow:
    def __init__(self, win, item):
        self.win, self.item = win, item
        self.label = QtWidgets.QLabel('<b>%s</b><br><span style="color:#555; font-size:11px">%s</span>' % (item.key, item.desc))
        self.label.setWordWrap(True)
        self.label.setMinimumWidth(300)
        self.label.setTextFormat(QtCore.Qt.RichText)
        self.label.setToolTip(item.desc)
        self.editor = QtWidgets.QDoubleSpinBox()
        self.editor.setLocale(QtCore.QLocale.c())
        self.editor.setDecimals(max(item.decimals, 0))
        self.editor.setRange(item.lo, item.hi)
        self.editor.setSingleStep(item.step)
        self.editor.setKeyboardTracking(False)
        self.editor.setFocusPolicy(QtCore.Qt.StrongFocus)
        self.editor.installEventFilter(win.nowheel)
        self.editor.setMinimumWidth(110)
        self.unit = QtWidgets.QLabel(item.unit)
        self.file_lbl = QtWidgets.QLabel('-')
        self.live_lbl = QtWidgets.QLabel('')
        self.live_lbl.setWordWrap(True)
        self.live_lbl.setMinimumWidth(150)
        live = [n.replace('_node', '') + '.' + par for n, par, lv in item.targets if lv]
        rest = [n.replace('_node', '') + '.' + par for n, par, lv in item.targets if not lv]
        txt = []
        if live:
            txt.append('<span style="color:#2e7d32">live: %s</span>' % ', '.join(live))
        if rest or item.readers:
            txt.append('<span style="color:#ef8f00">restart: %s</span>' % '; '.join(rest + list(item.readers)))
        if not item.targets and not item.readers:
            txt.append('')
        self.used = QtWidgets.QLabel('<br>'.join(txt) if txt else '')
        self.used.setWordWrap(True)
        self.used.setTextFormat(QtCore.Qt.RichText)
        self.used.setMinimumWidth(240)
        self.desc = QtWidgets.QLabel(item.desc)
        self.desc.setWordWrap(True)
        self.desc.setMinimumWidth(220)
        self.editor.valueChanged.connect(self._changed)
        self.help_btn = QtWidgets.QToolButton()
        self.help_btn.setText('?')
        self.help_btn.setToolTip('Help: what it does, how to find it, how to set it')
        self.help_btn.clicked.connect(self.show_help)
        namebox = QtWidgets.QWidget()
        nh = QtWidgets.QHBoxLayout(namebox)
        nh.setContentsMargins(0, 0, 0, 0)
        nh.addWidget(self.label, 1)
        nh.addWidget(self.help_btn, 0, QtCore.Qt.AlignTop)
        self.widgets = [namebox, self.editor, self.unit, self.file_lbl, self.live_lbl, self.used]
        self.file_value = None

    def show_help(self):
        what, find, how = G.help_for(self.item)
        self.win.show_help('%s  (robot_geometry.yaml)' % self.item.key, self.item.desc, what, find, how)

    def _changed(self, *_):
        self.update_marker()
        self.win.geo_redraw()

    def value(self):
        return self.editor.value()

    def set_file(self, v):
        self.file_value = float(v)
        self.file_lbl.setText(fmt_val(float(v)))
        self.editor.blockSignals(True)
        self.editor.setValue(float(v))
        self.editor.blockSignals(False)
        self.update_marker()

    def dirty(self):
        return self.file_value is not None and not P.values_equal(self.value(), self.file_value)

    def update_marker(self):
        self.editor.setStyleSheet('background:#fff3cd;' if self.dirty() else '')


class DiffDialog(QtWidgets.QDialog):
    def __init__(self, parent, path, diff, intro=None):
        super().__init__(parent)
        self.setWindowTitle('Check the diff before writing')
        self.resize(900, 600)
        v = QtWidgets.QVBoxLayout(self)
        lab = QtWidgets.QLabel(intro or ('This changes <b>%s</b>. Values go into one block at the end of the file; the rest stays as it is. '
                                         'A backup is written to tools/tuning/profiles/backups/. Nothing is written until you press Write.' % path))
        lab.setWordWrap(True)
        v.addWidget(lab)
        te = QtWidgets.QPlainTextEdit(diff)
        te.setReadOnly(True)
        te.setFont(QtGui.QFont('monospace'))
        v.addWidget(te, 1)
        bb = QtWidgets.QDialogButtonBox()
        w = bb.addButton('Write file', QtWidgets.QDialogButtonBox.AcceptRole)
        c = bb.addButton('Cancel', QtWidgets.QDialogButtonBox.RejectRole)
        w.clicked.connect(self.accept)
        c.clicked.connect(self.reject)
        v.addWidget(bb)


# =============================================================================================== terminal launcher
def terminal_argv(script):
    cands = [('x-terminal-emulator', ['-e']), ('gnome-terminal', ['--']), ('konsole', ['-e']), ('xfce4-terminal', ['-x']),
             ('lxterminal', ['-e']), ('mate-terminal', ['-x']), ('xterm', ['-e'])]
    for exe, pre in cands:
        if shutil.which(exe):
            return [exe] + pre + ['bash', '-lc', script]
    return None


def shell_script(command, root=REPO_ROOT):
    return ('cd %s; source /opt/ros/jazzy/setup.bash; [ -f install/setup.bash ] && source install/setup.bash; '
            'echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}"; echo "$ %s"; %s; echo; read -rp "Finished. Press Enter to close. "'
            % (shlex.quote(root), command.replace('"', '\\"').replace('$', '\\$'), command))


def run_in_terminal(command):
    argv = terminal_argv(shell_script(command))
    if argv is None:
        return False, 'No terminal program found (tried x-terminal-emulator, gnome-terminal, konsole, xfce4-terminal, xterm).'
    try:
        subprocess.Popen(argv, cwd=REPO_ROOT, start_new_session=True)
    except OSError as e:
        return False, 'Cannot start %s: %s' % (argv[0], e)
    return True, ''


# =============================================================================================== self test
def selftest(win, app, args):
    """Run without a human: nodes, read, set + read back, profile save/load/diff, screenshots. Returns an exit code."""
    def pump(sec):
        end = time.time() + sec
        while time.time() < end:
            if STOP['flag']:
                raise KeyboardInterrupt
            app.processEvents()
            time.sleep(0.02)

    def wait_for(cond, timeout, what):
        end = time.time() + timeout
        while time.time() < end:
            if STOP['flag']:
                raise KeyboardInterrupt
            app.processEvents()
            if cond():
                return True
            time.sleep(0.05)
        print('TIMEOUT waiting for', what)
        return False

    fails = []

    def check(ok, what):
        print(('PASS ' if ok else 'FAIL ') + what)
        if not ok:
            fails.append(what)

    win.resize(1900, 950)
    win.show()
    want = [n for n in args.expect.split(',') if n]
    wait_for(lambda: all(n in win.live_paths for n in want), 25, 'nodes ' + ','.join(want))
    pump(1.0)
    print('live nodes:', sorted(win.live_paths))
    print('expected chips green:', sorted(n for n in C.EXPECTED_NODES if n in win.live_paths))
    check(all(n in win.live_paths for n in want), 'all expected test nodes listed: %s' % want)

    # read parameters
    done = {}
    win.read_all(lambda: done.setdefault('all', True))
    wait_for(lambda: 'all' in done, 20, 'read_all')
    ok_rows = sum(1 for b in win.boxes.values() for bx in b for r in bx.rows if r.state == 'ok')
    miss = [(r.p.node, r.p.name) for b in win.boxes.values() for bx in b for r in bx.rows if r.state == 'missing']
    print('rows read ok: %d, not on node: %s' % (ok_rows, miss))
    check(ok_rows > 0, 'parameters read with the parameter services (%d rows)' % ok_rows)
    check(not miss, 'every catalogue parameter exists on the running nodes')

    # set one live parameter and read it back
    node, name = args.set_param.split('/')
    row = win.row(node, name)
    if row is None or row.state != 'ok':
        check(False, 'row %s/%s online' % (node, name))
    else:
        old = row.live
        new = round(old + row.p.step * 4, 6) if row.p.kind == 'float' else old
        res = {}
        win.set_param(row, new, lambda ok, why, v: res.update(ok=ok, why=why, v=v))
        wait_for(lambda: res, 10, 'set_param')
        print('set %s/%s %r -> %r: %s' % (node, name, old, new, res))
        check(res.get('ok') and P.values_equal(res.get('v'), new), 'set %s/%s live and read back %r' % (node, name, res.get('v')))
        # profile save, change, load+apply, diff
        win.profile_path = args.profile
        win.profile_edit.setText(args.profile)
        saved = {}
        win.save_live_profile(lambda ok: saved.setdefault('ok', ok))
        wait_for(lambda: saved, 20, 'save profile')
        check(saved.get('ok') and os.path.exists(args.profile), 'profile saved: %s' % args.profile)
        params, meta = P.load_profile(args.profile)
        check(P.values_equal(params.get(node, {}).get(name), new), 'profile holds the live value of %s/%s' % (node, name))
        res2 = {}
        win.set_param(row, old, lambda ok, why, v: res2.update(ok=ok, v=v))
        wait_for(lambda: res2, 10, 'restore')
        d = {}
        win.diff_profile(lambda rows: d.setdefault('rows', rows))
        wait_for(lambda: d, 20, 'diff')
        check(d.get('rows') is not None and any(r[0] == node and r[1] == name for r in d['rows']), 'diff shows the changed parameter')
        l = {}
        win.load_apply_profile(lambda ok, n, sk: l.update(ok=ok, n=n))
        wait_for(lambda: l, 40, 'load+apply')
        print('load+apply:', l)
        check(l.get('ok') == l.get('n') and l.get('n', 0) > 0, 'profile loaded and applied (%s of %s values)' % (l.get('ok'), l.get('n')))
        pump(0.5)
        check(P.values_equal(win.row(node, name).live, new), 'value after load = profile value %r' % new)
        # restore the original
        res3 = {}
        win.set_param(row, old, lambda ok, why, v: res3.update(ok=ok))
        wait_for(lambda: res3, 10, 'restore2')
        # progress in the profile file
        win.step_list.item(0).setCheckState(QtCore.Qt.Checked)
        _, meta2 = P.load_profile(args.profile)
        check('0' in [str(x) for x in meta2.get('steps_done', [])], 'checklist progress saved in the profile file')

    # geometry tab: live apply, restart flags, save with diff + .bak on a COPY of the file
    import tempfile
    tmpd = tempfile.mkdtemp(prefix='geo_selftest_')
    G.GEOMETRY_FILE = os.path.join(tmpd, 'robot_geometry.yaml')
    real_geo = os.path.join(REPO_ROOT, 'src', 'igvc_description', 'config', 'robot_geometry.yaml')
    shutil.copyfile(real_geo, G.GEOMETRY_FILE)
    win.geo_reload()
    d = {}
    win.geo_read_live(lambda: d.setdefault('r', True))
    wait_for(lambda: d, 15, 'geo_read_live')
    pump(0.3)
    fl = win.geo_rows['footprint_length']
    print('footprint_length: file %r, editor %r, live label: %s' % (fl.file_value, fl.value(), fl.live_lbl.text()))
    check('all' in fl.live_lbl.text() or 'differs' in fl.live_lbl.text(), 'geometry row shows live node values')
    old_fl = fl.value()
    fl.editor.setValue(old_fl + 0.05)
    pump(0.2)
    check(fl.dirty(), 'edited geometry value is marked as different from the file')
    ap = {}
    win.geo_apply_live(lambda n, t, rs: ap.update(n=n, t=t, rs=rs))
    wait_for(lambda: ap, 20, 'geo_apply_live')
    print('geometry apply:', ap)
    check(ap.get('n', 0) >= 1 and 'local_planner_node' in ap.get('rs', []), 'geometry applied to running nodes; planner reports restart needed')
    pl = win.backend.get_params('/local_planner_node', ['footprint_length', 'footprint_width', 'lidar_x'])
    print('planner geometry params:', pl)
    check(P.values_equal(pl['footprint_length'][1], old_fl + 0.05), 'planner footprint_length read back from the node')
    diff = win.geo_save(auto_confirm=True)
    saved = open(G.GEOMETRY_FILE).read()
    print(diff)
    check(diff and '+  footprint_length:' in diff and diff.count('\n-  ') == 1, 'save: diff shows exactly the changed line')
    check(os.path.exists(G.GEOMETRY_FILE + '.bak') and open(G.GEOMETRY_FILE + '.bak').read() == open(real_geo).read(), '.bak copy equals the old file')
    check(G.read_values(G.GEOMETRY_FILE)['footprint_length'] == round(old_fl + 0.05, 6), 'saved file holds the new value')
    check('# overall length' in saved, 'comments kept')
    # put the nodes back
    fl.editor.setValue(old_fl)
    ap2 = {}
    win.geo_apply_live(lambda n, t, rs: ap2.update(n=n))
    wait_for(lambda: ap2, 20, 'geo restore')
    G.GEOMETRY_FILE = real_geo
    win.geo_reload()
    win.geo_read_live()
    pump(1.0)

    # screenshots
    if args.shots_dir:
        os.makedirs(args.shots_dir, exist_ok=True)
        win.step_list.setCurrentRow(5)
        # help panel: click the ? of a planner parameter, check the three parts
        for b in win.boxes[C.CATALOG_BY_KEY[(args.set_param.split('/')[0], 'max_decel')].node]:
            r = [x for x in b.rows if x.p.name == 'max_decel']
            if r:
                r[0].help_btn.click()
        pump(0.3)
        htxt = win.help_view.toPlainText()
        check(all(k in htxt for k in ('1. What it does', '2. How to find or calculate it', '3. How to set it', 'stopping distance')), 'help panel shows the three parts for max_decel')
        win.profile_out.setPlainText('Example: press "Save live values to profile" or "Diff profile vs live".')
        pump(2.0)
        names = ['connection', 'drive', 'localization', 'planner', 'lane', 'obstacles', 'signs', 'serial', 'geometry', 'monitor', 'lidar', 'map', 'velocity', 'topics', 'camera', 'calibration', 'start', 'guided', 'profiles']
        for i, nm in enumerate(names):
            win.tabs.setCurrentIndex(i)
            if names[i] == 'geometry':
                win.geo_rows['camera_pitch'].help_btn.click()
            h = 950
            w = win.tabs.widget(i)
            if isinstance(w, QtWidgets.QScrollArea):
                h = min(3000, max(950, w.widget().sizeHint().height() + 230))
            elif names[i] == 'geometry':
                h = 2150
            win.resize(1900, h)
            pump(0.8)
            path = os.path.join(args.shots_dir, 'tuner_%02d_%s.png' % (i, nm))
            win.grab().save(path)
            print('screenshot', path)
    print('RESULT:', 'FAILED %s' % fails if fails else 'ALL PASSED')
    return 1 if fails else 0


def simcheck(win, app, args):
    """Run against the real stack (simulator): parameters against `ros2 param list`, live sets verified by a separate `ros2 param get`,
    every view with real data (screenshots), GUI rates against `ros2 topic hz`, camera bandwidth."""
    import re
    import subprocess

    def pump(sec):
        end = time.time() + sec
        while time.time() < end:
            if STOP['flag']:
                raise KeyboardInterrupt
            app.processEvents()
            time.sleep(0.02)

    def sh(cmd, timeout=40):
        return subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, env=os.environ).stdout.strip()

    fails = []

    def check(ok, what):
        print(('PASS ' if ok else 'FAIL ') + what, flush=True)
        if not ok:
            fails.append(what)

    win.resize(1900, 950)
    win.show()
    end = time.time() + 60
    while time.time() < end and not all(n in win.live_paths for n in ('local_planner_node', 'camera_node', 'pose_estimator_node', 'lane_estimator_node', 'lidar_obstacle_node', 'task_state_machine_node', 'slip_detector_node', 'occupancy_grid_mapping_node')):
        pump(0.5)
    pump(1.5)
    print('live nodes:', sorted(win.live_paths), flush=True)
    done = {}
    win.read_all(lambda: done.setdefault('a', True))
    end = time.time() + 30
    while time.time() < end and 'a' not in done:
        pump(0.1)
    rows = [r for bs in win.boxes.values() for b in bs for r in b.rows]
    ok_rows = [r for r in rows if r.state == 'ok']
    missing = [(r.p.node, r.p.name) for r in rows if r.state == 'missing']
    offline = sorted({r.p.node for r in rows if r.state == 'offline'})
    print('GUI rows read: %d ok, %d missing on a running node, nodes not running: %s' % (len(ok_rows), len(missing), offline), flush=True)
    check(len(ok_rows) > 100 and not missing, 'GUI catalogue rows exist on the running nodes (none missing)')

    # (b) three live sets, verified by a separate ros2 param get process
    for node, name in [x.split('/') for x in args.sim_params.split(',')]:
        row = win.row(node, name)
        old = row.live
        new = (old + 1) if row.p.kind == 'int' else round(old + row.p.step * 3, 6)
        res = {}
        win.set_param(row, new, lambda ok, why, v: res.update(ok=ok, v=v))
        end = time.time() + 15
        while time.time() < end and not res:
            pump(0.1)
        got = sh(['ros2', 'param', 'get', '/' + node, name])
        print('set %s/%s %r -> %r | ros2 param get: %s' % (node, name, old, new, got), flush=True)
        m = re.search(r'(-?\d+\.?\d*(?:e-?\d+)?)\s*$', got)
        check(bool(res.get('ok')) and m is not None and abs(float(m.group(1)) - new) < 1e-6, 'live set %s/%s verified by a separate ros2 param get' % (node, name))
        back = {}
        win.set_param(row, old, lambda ok, why, v: back.update(ok=ok))
        end = time.time() + 15
        while time.time() < end and not back:
            pump(0.1)

    # (c) views with real data
    win.tabs.setCurrentWidget(win.topics_page)
    win.refresh_topics()
    pump(25)
    h = win.hub
    scan = h.last('/scan')
    print('DATA lidar: scan rays %s, obstacles %s, dynamic %s' % (len(scan.ranges) if scan else None, len(h.last('/obstacle_list').obstacles) if h.last('/obstacle_list') else None,
                                                                 len(h.last('/dynamic_obstacles').obstacles) if h.last('/dynamic_obstacles') else None), flush=True)
    m = h.last('/map')
    print('DATA map: %s, tape cells %d, trail %d, waypoints %d, homing %d, checkpoints %d' % (('%dx%d' % (m.info.width, m.info.height)) if m else None, len(h.tape.cells),
                                                                                       len(h.trail.pts), len(h.waypoints), len(h.homing), len(h.checkpoints)), flush=True)
    print('DATA plots: ' + ', '.join('%s=%d' % (k, len(v.d)) for k, v in h.series.items()), flush=True)
    check(scan is not None and len(h.trail.pts) > 0 and len(h.series['cmd_v'].d) > 0, 'lidar scan, pose trail and cmd_vel series have real data')
    # topics tab: select /pose and look at the tree
    win.tabs.setCurrentWidget(win.topics_page)
    r = win.topic_rows.get(args.tree_topic)
    if r is not None:
        win.topic_table.selectRow(r)
        pump(3)
    print('DATA topics: %d rows, selected %s tree items %d' % (win.topic_table.rowCount(), win.topic_sel, win.topic_tree.topLevelItemCount()), flush=True)
    # measure
    win.measure_topics()
    pump(6)
    rates = {t: win.topic_table.item(rw, 4).text() for t, rw in win.topic_rows.items() if win.topic_table.item(rw, 4).text()}
    print('GUI measured rates (Hz):', {k: rates[k] for k in sorted(rates) if k in ('/scan', '/pose', '/cmd_vel', '/imu/data', '/obstacle_list', '/map')}, flush=True)
    bw = {t: win.topic_table.item(rw, 5).text() for t, rw in win.topic_rows.items() if win.topic_table.item(rw, 5).text()}
    # camera bandwidth and frame
    win.tabs.setCurrentWidget(win.cam_view.parentWidget())
    pump(3)
    topic = h.camera_topic()
    cm = h.last(topic)
    print('CAMERA topic %s, frame %s, enc %s, rate %.1f Hz' % (topic, ('%dx%d' % (cm.width, cm.height)) if cm else None, cm.encoding if cm else None, h.rate(topic)), flush=True)
    items = [(topic, type(cm))] if cm else []
    for t_ in ('/camera/image_annotated', '/camera/image_annotated/compressed'):
        if t_ != topic and win.backend.node.count_publishers(t_) > 0:
            from rosidl_runtime_py.utilities import get_message
            items.append((t_, get_message(win.topic_types_cache.get(t_, ['sensor_msgs/msg/Image'])[0])))
    meas = win.backend.measure_topics(items, 4.0) if items else {}
    print('CAMERA bandwidth measured (one topic at a time is not needed: raw subscriptions):', {k: (round(v[0], 1), V.fmt_bw(v[1])) for k, v in meas.items()}, flush=True)
    check(cm is not None and win.cam_view.qimg is not None, 'camera frame shown')
    # (d) compare with ros2 topic hz
    for t in ('/scan', '/pose', '/cmd_vel'):
        hzout = sh(['timeout', '12', 'ros2', 'topic', 'hz', t, '--window', '40'], timeout=30)
        mm = re.findall(r'average rate: ([0-9.]+)', hzout)
        gui = h.rate(t) if t in h.mons else win.mon[[m_[1] for m_ in win.mon].index(t)][0].rate_hz()
        print('RATE %s: GUI %.1f Hz | ros2 topic hz %s' % (t, gui, mm[-1] if mm else hzout[-80:]), flush=True)
        check(bool(mm) and abs(float(mm[-1]) - gui) <= 0.25 * float(mm[-1]) + 1.0, 'GUI rate of %s matches ros2 topic hz' % t)

    # screenshots of every tab with data
    os.makedirs(args.shots_dir, exist_ok=True)
    names = ['connection', 'drive', 'localization', 'planner', 'lane', 'obstacles', 'signs', 'serial', 'geometry', 'monitor', 'lidar', 'map', 'velocity', 'topics', 'camera']
    win.resize(1900, 950)
    for i, nm in enumerate(names):
        if nm in ('drive', 'localization', 'lane', 'obstacles', 'signs', 'serial', 'planner', 'geometry', 'connection'):
            continue
        win.tabs.setCurrentIndex(i)
        pump(2.5)
        path = os.path.join(args.shots_dir, 'sim_%02d_%s.png' % (i, nm))
        win.grab().save(path)
        print('screenshot', path, flush=True)
        if nm == 'map':
            win.map_follow_chk.setChecked(False)
            win.map_view.show_map_area()
            pump(1.5)
            path = os.path.join(args.shots_dir, 'sim_%02db_map_area.png' % i)
            win.grab().save(path)
            print('screenshot', path, flush=True)
            win.map_follow_chk.setChecked(True)
    print('RESULT:', 'FAILED %s' % fails if fails else 'ALL PASSED', flush=True)
    return 1 if fails else 0


def runcheck(win, app, args):
    """Run things from the GUI code path: one node restart, the simulator start / stop with the Gazebo lock, three scripts of the Calibration tab
    (one PASS, one INCONCLUSIVE, one stopped with Stop), then leftover checks with ps. Needs ROS_DOMAIN_ID and GZ_PARTITION of its own."""
    import subprocess
    fails = []

    def check(ok, what):
        print(('PASS ' if ok else 'FAIL ') + what, flush=True)
        if not ok:
            fails.append(what)

    def pump(sec):
        end = time.time() + sec
        while time.time() < end:
            if STOP['flag']:
                raise KeyboardInterrupt
            app.processEvents()
            time.sleep(0.02)

    def until(cond, timeout, what):
        end = time.time() + timeout
        while time.time() < end:
            if STOP['flag']:
                raise KeyboardInterrupt
            app.processEvents()
            if cond():
                return True
            time.sleep(0.05)
        print('TIMEOUT', what, flush=True)
        return False

    def sh(cmd, timeout=40):
        return subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, env=os.environ).stdout.strip()

    def group_pids(pgid):
        return sh(['pgrep', '-g', str(pgid)]).split()

    from PyQt5 import QtWidgets as QW
    msgs = []

    def fake(ret):                      # a modal dialog would block the offscreen test: record the text and answer
        return staticmethod(lambda *a, **k: (msgs.append(str(a[2]) if len(a) > 2 else ''), ret)[1])
    QW.QMessageBox.warning = fake(QW.QMessageBox.Ok)
    QW.QMessageBox.information = fake(QW.QMessageBox.Ok)
    QW.QMessageBox.question = fake(QW.QMessageBox.Yes)
    win.resize(1900, 950)
    win.show()
    pump(3)
    st = win.start_tab

    # ---- 1. one node restart from the GUI code path
    node = 'lidar_obstacle_node'
    check(node not in win.live_paths, '%s is not running before the test' % node)
    mp1 = st.start_node(node)
    check(mp1 is not None and until(lambda: node in win.live_paths, 40, 'node live'), 'GUI started %s with ros2 run (pid %s)' % (node, mp1.pid if mp1 else None))
    pump(2)
    win.read_node(node)
    pump(3)
    row = win.row(node, 'min_range')
    row.set_editor(0.2)                                  # the value the restarted node must use
    old_pid = mp1.pid
    check(win.restart_node(node), 'restart_node accepted for a GUI-started node')
    check(until(lambda: not mp1.alive(), 30, 'old stopped'), 'old process group %s is gone (signals %s)' % (old_pid, mp1.signals_sent))
    check(until(lambda: node in st.node_procs and st.node_procs[node] is not mp1 and st.node_procs[node].alive() and node in win.live_paths, 40, 'new live'),
          'node is back with a new pid %s' % (st.node_procs[node].pid if node in st.node_procs else None))
    pump(4)
    got = sh(['ros2', 'param', 'get', '/' + node, 'min_range'])
    print('ros2 param get min_range after restart:', got, flush=True)
    check('0.2' in got, 'the restarted node uses the value of the GUI (min_range 0.2) - checked with a separate ros2 param get')
    # a node that the GUI did not start is not restarted by the single-node path
    st.node_procs[node].stop()
    check(until(lambda: not st.node_procs[node].alive(), 30, 'node stopped'), 'Stop ends the node (signals %s)' % st.node_procs[node].signals_sent)

    # ---- 2. simulator start / stop with the Gazebo lock
    st.list.setCurrentRow([l['id'] for l in RUN.LAUNCHES].index('sim'))
    until(lambda: 'sim' in st.args_cache and st.arg_widgets, 40, 'launch args')
    check('compress_camera' in st.arg_widgets and 'gui' in st.arg_widgets, 'form built from --show-args has %d arguments (gui, compress_camera, ...)' % len(st.arg_widgets))
    st.arg_widgets['gui'].setChecked(False)
    st.arg_widgets['compress_camera'].setChecked(True)
    st.lock_edit.setText(args.lock)
    pump(0.5)
    print('command:', st.cmd_lbl.text(), flush=True)
    mp = st.start_selected(confirm=False)
    check(mp is not None and mp.alive(), 'simulator started by the GUI (pid %s)' % (mp.pid if mp else None))
    up = until(lambda: 'task_state_machine_node' in win.live_paths and 'local_planner_node' in win.live_paths, 150, 'sim stack live')
    check(up, 'simulator stack nodes are live: %s' % sorted(n for n in win.live_paths if not n.startswith('_')))
    pump(25)
    check('camera_annotated_compress' in win.live_paths or 'image_republisher' in win.live_paths, 'compress node of the launch is live (compress_camera:=true)')
    # bandwidth before / after: raw annotated image against its JPEG copy (raw subscriptions, 8 s)
    from rosidl_runtime_py.utilities import get_message
    pairs = [('/camera/image_annotated', get_message('sensor_msgs/msg/Image')), ('/camera/image_annotated/compressed', get_message('sensor_msgs/msg/CompressedImage'))]
    bw = win.backend.measure_topics(pairs, 8.0)
    for t, (hz, bps) in bw.items():
        print('BANDWIDTH %s: %.1f Hz, %s, %.0f kB per frame' % (t, hz, V.fmt_bw(bps), (bps / hz / 1e3) if hz else 0), flush=True)
    check(bw['/camera/image_annotated'][1] > 3 * bw['/camera/image_annotated/compressed'][1] > 0, 'the compressed topic needs less than a third of the raw bandwidth')
    win.tabs.setCurrentWidget(win.cam_view.parentWidget())
    pump(6)
    print('CAMERA note:', win.cam_view.note, flush=True)
    check(win.hub.camera_topic() == '/camera/image_annotated/compressed' and 'JPEG' in win.cam_view.note, 'the Camera tab prefers the compressed topic')
    win.grab().save(os.path.join(args.shots_dir, 'run_camera_compressed.png'))
    dup = st.start_selected(confirm=False)
    check(dup is None and any('already live' in m for m in msgs), 'a second copy of the stack is refused: "%s"' % (msgs[-1][:90].replace(chr(10), ' ') if msgs else ''))

    # ---- 3. calibration tab: PASS, INCONCLUSIVE, STOPPED
    ct = win.calib
    win.tabs.setCurrentWidget(ct)
    ct.select_id('qos')
    ct.fields['--topic'].setText('/scan')
    ct.run()
    until(lambda: ct.mp is not None and not ct.mp.alive() and ct.mp.code is not None, 60, 'qos scan')
    print('qos /scan:', ct.status.text(), flush=True)
    check(ct.mp.code == 0, 'script 1 (check_qos_compat /scan) PASS, exit %s' % ct.mp.code)
    ct.fields['--topic'].setText('/no_such_topic')
    ct.run()
    until(lambda: ct.mp is not None and not ct.mp.alive() and ct.mp.code is not None, 60, 'qos none')
    check(ct.mp.code == 2, 'script 2 (check_qos_compat on a topic without nodes) INCONCLUSIVE, exit %s' % ct.mp.code)
    ct.select_id('odom')
    ct.fields['--wait-secs'].setText('60')
    ct.run()
    pump(5)
    check(ct.mp.alive(), 'script 3 (check_odom_direction --wait-secs 60) is running, %.1f s' % ct.mp.elapsed())
    os.makedirs(args.shots_dir, exist_ok=True)
    win.grab().save(os.path.join(args.shots_dir, 'run_calibration_live.png'))
    pgid = ct.mp.pid
    ct.stop()
    check(until(lambda: not ct.mp.alive(), 15, 'stopped'), 'script 3 stopped with Stop (signals %s), result %s' % (ct.mp.signals_sent, ct.status.text()))
    check(ct.mp.stopped and group_pids(pgid) == [], 'no process of the script group %s is left' % pgid)
    log = ct.mp.log_file
    check(os.path.exists(log) and 'finished' in open(log).read(), 'log written: %s' % log)

    # ---- 4. screenshots, then stop the simulator
    win.tabs.setCurrentWidget(st)
    st.table.selectRow(st.procs.index([x for x in st.procs if x[0] is mp][0]))
    pump(2)
    win.grab().save(os.path.join(args.shots_dir, 'run_start_stop_live.png'))
    spid = mp.pid
    members_before = group_pids(spid)
    print('simulator group %d has %d processes before Stop' % (spid, len(members_before)), flush=True)
    st.stop_selected()
    check(until(lambda: not mp.alive(), 60, 'sim stopped'), 'simulator stopped by the GUI (signals %s, exit %s)' % (mp.signals_sent, mp.code))
    pump(2)
    left = group_pids(spid)
    check(left == [], 'no process of the simulator group %d is left (ps: %s)' % (spid, left))
    win.tabs.setCurrentWidget(st)
    pump(1)
    win.grab().save(os.path.join(args.shots_dir, 'run_start_stop_stopped.png'))
    check(not [n for n in sh(['ros2', 'node', 'list']).split() if 'task_state_machine' in n], 'no simulator node is left on the domain')
    print('RESULT:', 'FAILED %s' % fails if fails else 'ALL PASSED', flush=True)
    return 1 if fails else 0


def _slug(t):
    return ''.join(c.lower() if c.isalnum() else '_' for c in t).strip('_').replace('__', '_')


# =============================================================================================== main
def main(argv=None):
    ap = argparse.ArgumentParser(description='IGVC rover tuning GUI')
    ap.add_argument('--profile', default=None, help='profile file (default tools/tuning/profiles/current.yaml)')
    ap.add_argument('--selftest', action='store_true', help='run the automatic test and exit')
    ap.add_argument('--shots-dir', default=None, help='selftest: save a screenshot of every tab here')
    ap.add_argument('--expect', default='', help='selftest: comma separated nodes that must be live')
    ap.add_argument('--simcheck', action='store_true', help='check against the running simulator (see docs/bringup/TUNING_GUI.md)')
    ap.add_argument('--runcheck', action='store_true', help='test running scripts and launches from the GUI (needs its own ROS_DOMAIN_ID and GZ_PARTITION)')
    ap.add_argument('--lock', default='/tmp/gz.lock', help='runcheck: Gazebo lock file')
    ap.add_argument('--sim-params', default='camera_node/sign_arm_hist_s,camera_node/sign_arm_mask_pad_px,checkpoint_correction_node/scan_match_max_gyro')
    ap.add_argument('--tree-topic', default='/pose')
    ap.add_argument('--light', action='store_true', help='light mode: no camera, slow views (default when started in an ssh session)')
    ap.add_argument('--full', action='store_true', help='full mode even in an ssh session')
    ap.add_argument('--set-param', default='local_planner_node/lane_gain', help='selftest: node/parameter to set and read back (a live float)')
    args = ap.parse_args(argv)
    if (args.selftest or args.simcheck or args.runcheck) and not args.profile:
        args.profile = os.path.join(P.PROFILE_DIR, 'selftest.yaml')

    if sys.platform.startswith('linux') and os.environ.get('QT_QPA_PLATFORM', '') not in ('offscreen', 'minimal', 'vnc') \
            and not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        sys.stderr.write('ERROR: there is no display (DISPLAY and WAYLAND_DISPLAY are not set).\n'
                         '  On the laptop: start the GUI in a desktop session.\n'
                         '  Over ssh: connect with  ssh -X pi@<ip>  (or ssh -Y), then start the GUI again.\n'
                         '  The rover needs no screen: run the GUI on the laptop with the same ROS_DOMAIN_ID (docs/bringup/TUNING_GUI.md, section SSH).\n')
        return 3
    def _on_signal(signum, frame):
        STOP['flag'] = True
        QtWidgets.QApplication.quit()
    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)
    light = args.light or (bool(os.environ.get('SSH_CONNECTION')) and not args.full and not args.selftest)
    app = QtWidgets.QApplication(sys.argv[:1])
    sig_tick = QtCore.QTimer()               # lets the Python signal handler run while Qt is in its event loop
    sig_tick.timeout.connect(lambda: None)
    sig_tick.start(200)
    try:
        backend = Backend()
    except Exception as e:      # noqa: BLE001
        QtWidgets.QMessageBox.critical(None, 'IGVC Tuner', 'Cannot start ROS 2 (rclpy): %s\n\nStart the GUI with tools/tuning/igvc_tuner so that '
                                       '/opt/ros/jazzy/setup.bash is sourced.' % e)
        return 2
    win = MainWindow(backend, args.profile, light)
    try:
        if args.runcheck:
            rc = runcheck(win, app, args)
        elif args.simcheck:
            rc = simcheck(win, app, args)
        elif args.selftest:
            rc = selftest(win, app, args)
        else:
            win.resize(1500, 950)
            win.show()
            rc = app.exec_()
    except KeyboardInterrupt:
        rc = 143
    finally:
        win.shutdown()
        win.close()
        backend.shutdown()
    return 143 if STOP['flag'] and rc == 0 else rc


if __name__ == '__main__':
    sys.exit(main())
