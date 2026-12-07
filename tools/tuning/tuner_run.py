"""Pure helpers for running scripts and launch files from the tuning GUI (no Qt, no rclpy). Tested in tests/test_tuner_run.py.

Everything listed here exists in the repository or in the ros2-troubleshooting skill; the argument names and defaults were read from the
files (argparse in the scripts, `ros2 launch ... --show-args` for the launch files).
"""
import os
import re
import shlex
import sys
import tempfile
import time

import tuner_profiles as P

REPO_ROOT = P.REPO_ROOT
LOG_DIR = os.path.join(P.HERE, 'logs')

# ---------------------------------------------------------------- output classification and exit codes
_RULES = [
    ('error', re.compile(r'\b(ERROR|Traceback|Exception|FATAL|CRITICAL)\b|\[ERROR\]', re.I)),
    ('fail', re.compile(r'\[FAIL\]|\bFAIL(ED)?\b')),
    ('inconclusive', re.compile(r'\[INCONCLUSIVE\]|\bINCONCLUSIVE\b')),
    ('warn', re.compile(r'\b(WARN(ING)?)\b|\[WARN\]', re.I)),
    ('pass', re.compile(r'\[(PASS|OK)\]|\bPASS(ED)?\b')),
]


def classify_line(line):
    """'error' | 'fail' | 'inconclusive' | 'warn' | 'pass' | 'info'. First rule that matches wins (an ERROR line stays an error)."""
    for kind, rx in _RULES:
        if rx.search(line):
            return kind
    return 'info'


LINE_COLORS = {'error': '#c62828', 'fail': '#c62828', 'inconclusive': '#ef8f00', 'warn': '#ef8f00', 'pass': '#2e7d32', 'info': '#222222'}


def exit_text(code, stopped=False):
    """(text, color) for an exit code. 0 PASS, 1 FAIL, 2 INCONCLUSIVE (the convention of the check scripts); other codes are shown as they are."""
    if stopped:
        return 'STOPPED (exit %s)' % code, '#ef8f00'
    if code == 0:
        return 'PASS (0)', '#2e7d32'
    if code == 1:
        return 'FAIL (1)', '#c62828'
    if code == 2:
        return 'INCONCLUSIVE (2)', '#ef8f00'
    if code is not None and code < 0:
        return 'killed by signal %d' % (-code), '#c62828'
    return 'exit %s' % code, '#c62828'


STOP_PLANS = {
    # (signal name, seconds to wait BEFORE sending it, counted from the previous step)
    'launch': [('SIGINT', 0.0), ('SIGTERM', 10.0), ('SIGKILL', 5.0)],       # ros2 launch shuts its children down on SIGINT
    'script': [('SIGTERM', 0.0), ('SIGKILL', 3.0)],
}


def stop_plan(kind):
    return list(STOP_PLANS[kind])


def stop_plan_signals(kind):
    return [s for s, _ in STOP_PLANS[kind]]


# ---------------------------------------------------------------- argparse / launch argument parsing
def parse_help_flags(text):
    """Set of option flags (--name) that an argparse --help text mentions in its usage and option lines."""
    return set(re.findall(r'(?<![\w-])(--[a-zA-Z][\w-]*)', text))


def parse_show_args(text):
    """`ros2 launch ... --show-args` output -> [{'name', 'desc', 'default'}] in file order."""
    out, cur = [], None
    for raw in text.splitlines():
        line = raw.rstrip()
        m = re.match(r"^\s+'([A-Za-z_][\w]*)':\s*$", line)
        if m:
            cur = {'name': m.group(1), 'desc': '', 'default': None}
            out.append(cur)
            continue
        if cur is None:
            continue
        m = re.match(r"^\s+\(default: '(.*)'\)\s*$", line)
        if m:
            cur['default'] = m.group(1)
            cur = None
            continue
        if line.strip():
            cur['desc'] = (cur['desc'] + ' ' + line.strip()).strip()
    return out


def launch_arg_kind(arg):
    d = arg['default']
    if d in ('true', 'false'):
        return 'bool'
    return 'str'


def launch_command(spec, values, lock=None):
    """argv of a launch. spec: LAUNCHES entry. values: {arg: 'text'}; only arguments that differ from the default are passed."""
    args = ['%s:=%s' % (k, v) for k, v in values.items()]
    argv = list(spec['argv']) + args
    if lock:
        argv = ['flock', lock] + argv
    return argv


# ---------------------------------------------------------------- the launches that exist
def _ros2_launch(pkg, f):
    return ['ros2', 'launch', pkg, f]


LAUNCHES = [
    {'id': 'rover', 'title': 'Real rover: full stack', 'file': 'src/igvc_bringup/launch/rover_bringup.launch.py', 'argv': _ros2_launch('igvc_bringup', 'rover_bringup.launch.py'),
     'show': _ros2_launch('igvc_bringup', 'rover_bringup.launch.py') + ['--show-args'], 'moves': True,
     'key_nodes': ['pose_estimator_node', 'local_planner_node', 'serial_bridge_node', 'task_state_machine_node'],
     'note': 'Runs on the Raspberry Pi 5 with the Mega connected. It can drive the motors.'},
    {'id': 'sensors', 'title': 'Sensors only', 'file': 'src/igvc_bringup/launch/sensors.launch.py', 'argv': _ros2_launch('igvc_bringup', 'sensors.launch.py'),
     'show': _ros2_launch('igvc_bringup', 'sensors.launch.py') + ['--show-args'], 'moves': False, 'key_nodes': ['lidar_obstacle_node', 'camera_node'],
     'note': 'LiDAR driver, IMU source, camera_node, obstacle nodes. Does not start the planner or the serial bridge.'},
    {'id': 'teleop', 'title': 'Teleop (joystick)', 'file': 'src/igvc_bringup/launch/teleop.launch.py', 'argv': _ros2_launch('igvc_bringup', 'teleop.launch.py'),
     'show': _ros2_launch('igvc_bringup', 'teleop.launch.py') + ['--show-args'], 'moves': True, 'key_nodes': [],
     'note': 'Joystick drives /cmd_vel. It can drive the motors.'},
    {'id': 'bench', 'title': 'Bench bring-up (wheels off the ground)', 'file': 'tools/bringup/bench.launch.py',
     'argv': ['ros2', 'launch', os.path.join(REPO_ROOT, 'tools', 'bringup', 'bench.launch.py')],
     'show': ['ros2', 'launch', os.path.join(REPO_ROOT, 'tools', 'bringup', 'bench.launch.py'), '--show-args'], 'moves': True,
     'key_nodes': ['serial_bridge_node'], 'note': 'Hardware drivers and the serial bridge only, no Gazebo (tools/bringup/README.md).'},
    {'id': 'sim', 'title': 'Simulator (Gazebo)', 'file': 'src/igvc_simulation/launch/simulation.launch.py', 'argv': _ros2_launch('igvc_simulation', 'simulation.launch.py'),
     'show': _ros2_launch('igvc_simulation', 'simulation.launch.py') + ['--show-args'], 'moves': False,
     'key_nodes': ['pose_estimator_node', 'local_planner_node'], 'lock': True,
     'note': 'Starts Gazebo and the stack. Only one simulator at a time: the Gazebo lock keeps two sessions apart.'},
]
LAUNCH_BY_ID = {l['id']: l for l in LAUNCHES}


def poc_bench_command(n, out_dir, headless=True):
    argv = ['python3', os.path.join(REPO_ROOT, 'tools', 'validation', 'robust', 'poc_bench.py'), str(int(n))]
    if headless:
        argv.append('--headless')
    return argv + ['--out', out_dir]


# presets: {name: {launch id: {arg: value}}}; an argument that the launch file does not have is skipped (and reported), never invented
PRESETS = {
    'PoC run': {'rover': {'arm_enabled': 'false', 'speed_source': 'flow', 'use_battery_voltage': 'false'}},
    'Bench test wheels up': {'bench': {}},
    'Sim': {'sim': {'gui': 'false', 'rviz': 'false', 'arm_enabled': 'false'}},
}
# TODO(movers_enabled): another worker adds a `movers_enabled` launch argument later. The form is built from --show-args, so it shows up
# by itself; add it to the presets above when it exists.


def apply_preset(preset_values, available_names):
    """(values, skipped): values for the arguments that exist, and the names that the launch file does not have."""
    ok = {k: v for k, v in preset_values.items() if k in available_names}
    return ok, [k for k in preset_values if k not in available_names]


def node_executable(node):
    """(package, executable) of a node from the catalogue source path: src/<package>/<package>/<file>.py."""
    import tuner_catalog as C
    path = C.NODE_SOURCES[node]
    return path.split('/')[1], node


def write_params_file(node, values, directory=None):
    """Write a ROS 2 params file for one node from {name: value} and return its path."""
    d = directory or tempfile.mkdtemp(prefix='igvc_tuner_params_')
    path = os.path.join(d, '%s.yaml' % node)
    P.save_profile(path, {node: dict(values)})
    return path


def node_command(node, params_path):
    pkg, exe = node_executable(node)
    return ['ros2', 'run', pkg, exe, '--ros-args', '-r', '__node:=%s' % node, '--params-file', params_path]


def refuse_second_copy(spec_key_nodes, live_nodes):
    """Names of the key nodes that are already live: starting the stack again would run two copies."""
    return [n for n in spec_key_nodes if n in live_nodes]


# ---------------------------------------------------------------- calibration and check scripts
def F(flag, kind, default, help_, **kw):
    d = {'flag': flag, 'kind': kind, 'default': default, 'help': help_}
    d.update(kw)
    return d


SKILL_DIRS = [os.path.join(os.path.expanduser('~'), '.claude', 'skills', 'ros2-troubleshooting', 'scripts'),
              os.path.join(REPO_ROOT, '.agents', 'skills', 'ros2-troubleshooting', 'scripts')]


def skill_script(name):
    for d in SKILL_DIRS:
        p = os.path.join(d, name)
        if os.path.exists(p):
            return p
    return os.path.join(SKILL_DIRS[-1], name)


CALIB = [
    {'id': 'motor', 'title': 'Motor calibration (gain, lag, spin)', 'path': 'tools/calibration/motor_calibration.py', 'moves': True, 'interactive': True,
     'measures': 'straight: motor_gain (speed measured with a tape / commanded speed). step: motor_tau (time to 63 percent of the yaw rate). spin: yaw gain. '
                 'Guide step 3c. The straight test asks for the distance you measured: type it in the input line below and press Send.',
     'safety': 'THE ROVER MOVES. Clear area of at least 5 m x 2 m, E-stop in your hand, battery checked, bridge + IMU + battery topics live. '
               'Limits of the script: 0.3 m/s, 1.5 rad/s, 5 s. The script publishes /cmd_vel itself (the GUI never does).',
     'pre': ['--confirm'], 'sub': {
         'straight': [F('--speeds', 'floats', '0.1 0.2 0.3', 'commanded speeds in m/s, separated by spaces'), F('--duration', 'float', '4.0', 'seconds per run')],
         'step': [F('--w', 'float', '0.8', 'commanded yaw rate in rad/s'), F('--duration', 'float', '3.0', 'seconds')],
         'spin': [F('--w', 'float', '0.8', 'commanded yaw rate in rad/s'), F('--duration', 'float', '4.0', 'seconds')]},
     'results': [(r'Mean gain k = ([0-9.]+)', 'motor_gain', [('pose_estimator_node', 'motor_gain'), ('slip_detector_node', 'motor_gain')]),
                 (r'motor_tau = ([0-9.]+) s', 'motor_tau', [('pose_estimator_node', 'motor_tau'), ('slip_detector_node', 'motor_tau')])]},
    {'id': 'flow', 'title': 'Flow sensor scale (flow_calib.py)', 'path': 'tools/validation/robust/flow_calib.py', 'moves': False, 'interactive': True,
     'measures': 'flow_scale_init = flow distance / true distance over a taped straight run (guide step 5). Mode real: press Enter at the first mark (Send Enter), '
                 'drive the rover by hand or with teleop, press Enter at the second mark. Mode sim needs the Gazebo test harness: not for the rover.',
     'safety': 'The script does not drive the rover; YOU do. In mode real keep the area clear and the E-stop in reach. Needs /vo_speed (serial_bridge_node enable_flow_vo:=true).',
     'pre': [], 'positional': F(None, 'choice', 'real', 'mode', choices=['sim', 'real']),
     'fields': [F('--distance', 'float', '6.0', 'taped distance in metres'), F('--speed', 'float', '0.3', 'drive speed in m/s (sim mode only)'),
                F('--runs', 'int', '3', 'repeats (sim mode)')],
     'results': [(r'flow_scale_init: ([0-9.]+)', 'flow_scale_init', [('pose_estimator_node', 'flow_scale_init')])]},
    {'id': 'qos', 'title': 'QoS compatibility of a topic (check_qos_compat.py)', 'path': 'SKILL:check_qos_compat.py', 'moves': False, 'interactive': False,
     'measures': 'Does every publisher of a topic match every subscriber (reliability, durability, deadline)? 0 PASS, 1 FAIL, 2 inconclusive. ros2 topic echo cannot show this.',
     'safety': 'Read only. Needs the nodes to run.', 'pre': [],
     'fields': [F('--topic', 'str', '/scan', 'topic to check', required=True), F('--wait', 'float', '5.0', 'seconds for DDS discovery')], 'results': []},
    {'id': 'tf', 'title': 'TF tree and sensor mounts (check_tf_tree.py)', 'path': 'SKILL:check_tf_tree.py', 'moves': False, 'interactive': False,
     'measures': 'Do the TF chains resolve, and which xyz / roll pitch yaw does each sensor mount have (compare with the real rover; REP 103).',
     'safety': 'Read only. Needs robot_state_publisher (the URDF) running.', 'pre': [],
     'fields': [F('--sensors', 'str', 'lidar_link,imu_link,camera_link', 'comma separated sensor frames'), F('--no-global', 'bool', True, 'skip map to odom to base checks'),
                F('--base', 'str', 'base_link', 'base frame'), F('--timeout', 'float', '5.0', 'seconds per lookup')], 'results': []},
    {'id': 'imu', 'title': 'IMU gravity check (check_imu_gravity.py)', 'path': 'SKILL:check_imu_gravity.py', 'moves': False, 'interactive': False,
     'measures': 'With the rover flat and still, gravity must be about +9.81 on +Z in base_link (guide step 4).',
     'safety': 'Read only. Keep the rover still on a level floor.', 'pre': [],
     'fields': [F('--topic', 'str', '/imu/data', 'IMU topic'), F('--base', 'str', 'base_link', 'level base frame'),
                F('--assume-aligned', 'bool', False, 'skip TF: the message axes already match base_link'), F('--samples', 'int', '50', 'samples'),
                F('--timeout', 'float', '10.0', 'seconds')], 'results': []},
    {'id': 'odom', 'title': 'Odometry direction (check_odom_direction.py)', 'path': 'SKILL:check_odom_direction.py', 'moves': False, 'interactive': True,
     'measures': 'You push the rover about 1 m forward by hand; the odometry must move forward too (REP 103). With --wait-secs it does not wait for Enter.',
     'safety': 'You push the rover by hand: motors OFF or wheels free, E-stop in reach. The script does not drive.', 'pre': [],
     'fields': [F('--topic', 'str', '/odometry/filtered_own', 'odometry topic (the rover publishes /odometry/filtered_own)'), F('--dist', 'float', '1.0', 'distance you will push (m)'),
                F('--timeout', 'float', '10.0', 'seconds per sample'), F('--wait-secs', 'float', '', 'wait this many seconds for the push instead of pressing Enter (empty = prompt)')],
     'results': []},
]
BOARD_HOWTO = ('Print docs/bringup/checkerboard_9x6_25mm.png at 100 percent (no "fit to page") on a stiff flat board and measure one square: it must be 25 mm '
               '(if not, type the real size in --square). ')
_CAL_F = [F('--cols', 'int', '9', 'inner corners along the long side'), F('--rows', 'int', '6', 'inner corners along the short side'),
          F('--square', 'float', '0.025', 'square side in metres (measure the printed board)')]


def _camera_entries():
    out = []
    for cam, label, prefix, hfov_t, z_t, pitch_t in (
            ('top', 'Top camera', 'camera_', ('lane_estimator_node', 'hfov'), ('lane_estimator_node', 'cam_z'), ('lane_estimator_node', 'cam_pitch')),
            ('bottom', 'Bottom camera', 'camera_down_', ('lane_estimator_node', 'down_hfov'), ('lane_estimator_node', 'down_cam_z'), ('lane_estimator_node', 'down_cam_pitch'))):
        out.append({
            'id': 'cam_%s_intrinsics' % cam, 'title': '%s: intrinsics (checkerboard)' % label, 'path': 'tools/calibration/camera_intrinsics.py', 'moves': False,
            'interactive': False, 'fixed': ['--camera', cam], 'preview': '/tmp/igvc_calib_%s_intrinsics.png' % cam,
            'measures': 'Focal length, image centre, lens distortion and the real field of view of the %s camera (cv2.calibrateCamera). Writes camera_%s_intrinsics.yaml '
                        'and prints camera_hfov values for robot_geometry.yaml. The picture below shows the detected corners and which image cells the board has covered.' % (cam, cam),
            'safety': 'The rover does not move. The camera driver must run (ros2 topic hz shows the image topic). Press Stop to calibrate with the views collected so far.',
            'howto': BOARD_HOWTO + 'Hold the board by its white edge in front of the camera and move it slowly: near and far, in all nine image cells (corners of the image too), '
                     'tilted left, right, up AND down by about 30 degrees. Keep it still for a moment at each pose. It collects 25 sharp, different views by itself. '
                     'Good result: RMS reprojection error under 0.5 px (usable under 1.0), fx and fy within 3 percent, image centre near the middle. Copy the printed '
                     '%shfov into robot_geometry.yaml and set the lane_estimator_node parameter %s to the saved YAML path.' % (prefix, 'intrinsics_file' if cam == 'top' else 'down_intrinsics_file'),
            'pre': [], 'fields': _CAL_F + [F('--views', 'int', '25', 'good, different views to collect'), F('--min-views', 'int', '12', 'fewest views accepted on Stop or time out'),
                                           F('--timeout', 'float', '900', 'seconds before it calibrates with what it has')],
            'results': [(r'%shfov: ([0-9.]+)' % prefix, 'camera_hfov' if cam == 'top' else 'camera_down_hfov', [hfov_t])]})
        out.append({
            'id': 'cam_%s_mount' % cam, 'title': '%s: mount (height, pitch, ground check)' % label, 'path': 'tools/calibration/camera_mount.py', 'moves': False,
            'interactive': False, 'fixed': ['--camera', cam], 'preview': '/tmp/igvc_calib_%s_mount.png' % cam,
            'measures': 'Height, pitch, roll and yaw of the %s camera from a checkerboard lying flat on the floor (cv2.solvePnP, needs the intrinsics first), compared with '
                        'robot_geometry.yaml, and the error in cm when the lane estimator projector puts the board corners on the ground.' % cam,
            'safety': 'The rover does not move: park it on a flat floor, motors off. The camera driver must run.',
            'howto': BOARD_HOWTO + 'Lay the board flat on the floor in front of the rover, its long side (9 corners) across the rover, centred on the rover centre line, '
                     'fully inside the image (bottom camera: about 0.8 to 1.2 m from the mid-axle point; top camera: 1.5 m or more, then a bigger printed board with --square set). '
                     'Measure from the middle of the wheel axles (on the ground) forward to the CENTRE of the board corner grid: that is --board-x. If it is left of the centre line give '
                     '--board-y (+ = left). Good result: ground error under 2 cm; height within 1 cm of your tape measure; pitch within 0.5 degree of a phone level. '
                     'A large roll or yaw means the camera is crooked on its bracket: fix the bracket first.',
            'pre': [], 'fields': [F('--board-x', 'float', '', 'metres from base_link forward to the board centre (required)', required=True),
                                  F('--board-y', 'float', '0.0', 'metres left of the centre line to the board centre')] + _CAL_F +
                                 [F('--frames', 'int', '15', 'frames with the board to measure (median)'), F('--timeout', 'float', '60', 'seconds to wait')],
            'results': [(r'%sz: ([0-9.]+)' % prefix, '%scam height z' % ('' if cam == 'top' else 'down '), [z_t]),
                        (r'%spitch: (-?[0-9.]+)' % prefix, '%scam pitch (rad)' % ('' if cam == 'top' else 'down '), [pitch_t])]})
    return out


CALIB += _camera_entries()
CALIB_BY_ID = {c['id']: c for c in CALIB}
# Scripts that exist but are NOT wired in, with the reason:
NOT_WIRED = [
    ('tools/bringup/calibrate_kinematics.py', 'needs wheel encoder ticks; the rover has no encoders (see tools/bringup/README.md)'),
    ('tools/tuning/interactive_arm_jogger.py, interactive_arm_ik_tuner.py', 'full-screen keyboard programs; they need a real terminal'),
    ('tools/validation/robust/s6_estop_watchdog.py', 'needs the Gazebo test harness (use the Start / Stop tab, PoC bench)'),
    ('tools/real/check_*.py', 'exist only on the real-rover branch; they appear here by themselves when the file exists'),
]


def script_path(c):
    p = c['path']
    return skill_script(p.split(':', 1)[1]) if p.startswith('SKILL:') else os.path.join(REPO_ROOT, p)


def extra_real_scripts(root=REPO_ROOT):
    """tools/real/check_*.py of the real-rover branch, when present in this checkout (not wired by hand: no output format was read)."""
    d = os.path.join(root, 'tools', 'real')
    return sorted(os.path.join(d, f) for f in os.listdir(d) if f.startswith('check_') and f.endswith('.py')) if os.path.isdir(d) else []


def fields_for(c, sub=None):
    if 'sub' in c:
        return c['sub'][sub or sorted(c['sub'])[0]]
    return c.get('fields', [])


def build_command(c, values, sub=None):
    """argv of a calibration script. values: {flag: text or bool}. Raises ValueError for a missing required value or a bad number."""
    argv = ['python3', script_path(c)] + list(c.get('pre', [])) + list(c.get('fixed', []))
    pos = c.get('positional')
    if pos is not None:
        v = values.get('__positional__', pos['default'])
        if v:
            argv.append(str(v))
    if 'sub' in c:
        argv.append(sub or sorted(c['sub'])[0])
    for f in fields_for(c, sub):
        v = values.get(f['flag'], f['default'])
        if f['kind'] == 'bool':
            if v:
                argv.append(f['flag'])
            continue
        v = str(v).strip()
        if v == '':
            if f.get('required'):
                raise ValueError('%s is required' % f['flag'])
            continue
        if f['kind'] == 'floats':
            parts = v.split()
            [float(x) for x in parts]
            argv += [f['flag']] + parts
        else:
            if f['kind'] == 'float':
                float(v)
            elif f['kind'] == 'int':
                int(v)
            argv += [f['flag'], v]
    return argv


def declared_flags(c):
    """All flags that the registry passes to the script (checked against its --help output at run time and in tests)."""
    flags = set()
    for fs in ([c['sub'][k] for k in c['sub']] if 'sub' in c else [c.get('fields', [])]):
        flags |= {f['flag'] for f in fs}
    return flags | set(c.get('pre', [])) | fixed_flags(c)


def fixed_flags(c):
    """The flags of the fixed arguments of an entry (['--camera', 'top'] -> {'--camera'}); the form does not offer them."""
    return {x for x in c.get('fixed', []) if x.startswith('--')}


def parse_results(c, text):
    """[{label, value (float), targets [(node, param)]}] for the result lines of a calibration script whose output format was read.
    The last match of every pattern wins (the scripts print the final number last)."""
    out = []
    for rx, label, targets in c.get('results', []):
        m = list(re.finditer(rx, text))
        if m:
            out.append({'label': label, 'value': float(m[-1].group(1)), 'targets': list(targets)})
    return out


def log_path(script_id, now=None):
    os.makedirs(LOG_DIR, exist_ok=True)
    return os.path.join(LOG_DIR, '%s_%s.log' % (script_id, time.strftime('%Y%m%d-%H%M%S', time.localtime(now))))


def shell_quote(argv):
    return ' '.join(shlex.quote(a) for a in argv)
