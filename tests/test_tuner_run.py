"""Running scripts and launch files from the GUI: output classes, exit codes, stop plans, argument parsing, result parsing, process groups."""
import os
import signal
import subprocess
import sys
import time

import pytest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, os.path.join(ROOT, 'tools', 'tuning'))

import tuner_catalog as C       # noqa: E402
import tuner_profiles as P      # noqa: E402
import tuner_run as R           # noqa: E402

SHOW_ARGS = """Arguments (pass arguments as '<name>:=<value>'):
    'arm_enabled':
        true = the manipulator is fitted: start the arm nodes and use the payload stage. Default false (PoC round, no arm)
        (default: 'false')
    'params_file':
        Path to rover parameter YAML configuration
        (default: '/home/x/install/igvc_bringup/share/igvc_bringup/config/rover_params.yaml')
    'camera_jpeg_quality':
        JPEG quality 1..100 of /camera/image_annotated/compressed (lower = smaller, blurrier)
        (default: '80')

    'mega_port':
        no description given
        (default: '/dev/ttyMEGA')
    'gz_args':
        Arguments to be passed to Gazebo Sim
        (default: '')
"""


def test_classify_line():
    k = R.classify_line
    assert k('[ERROR] [launch]: Caught exception') == 'error'
    assert k('Traceback (most recent call last):') == 'error'
    assert k('[FAIL] /a -> /b') == 'fail'
    assert k('[PASS] /fake -> /local_planner_node') == 'pass'
    assert k('[INCONCLUSIVE] /x: discovered 0 publishers') == 'inconclusive'
    assert k('[WARN] [x]: something') == 'warn'
    assert k('WARNING: runs disagree by more than 2 %') == 'warn'
    assert k('[OK] base_link -> lidar_link') == 'pass'
    assert k('Mean gain k = 0.912') == 'info'
    assert k('[ERROR] but also FAIL') == 'error'


def test_exit_text_mapping():
    assert R.exit_text(0)[0] == 'PASS (0)'
    assert R.exit_text(1)[0] == 'FAIL (1)'
    assert R.exit_text(2)[0] == 'INCONCLUSIVE (2)'
    assert R.exit_text(7)[0] == 'exit 7'
    assert R.exit_text(-9)[0] == 'killed by signal 9'
    assert R.exit_text(0, stopped=True)[0].startswith('STOPPED')
    assert R.exit_text(0)[1] != R.exit_text(1)[1]


def test_stop_plans():
    assert R.stop_plan('launch') == [('SIGINT', 0.0), ('SIGTERM', 10.0), ('SIGKILL', 5.0)]
    assert R.stop_plan('script') == [('SIGTERM', 0.0), ('SIGKILL', 3.0)]
    for kind in ('launch', 'script'):
        for name, _ in R.stop_plan(kind):
            assert hasattr(signal, name)
    R.STOP_PLANS['launch'][0] == ('SIGINT', 0.0)


def test_parse_show_args():
    a = R.parse_show_args(SHOW_ARGS)
    assert [x['name'] for x in a] == ['arm_enabled', 'params_file', 'camera_jpeg_quality', 'mega_port', 'gz_args']
    assert a[0]['default'] == 'false' and 'PoC round' in a[0]['desc']
    assert a[1]['default'].endswith('rover_params.yaml')
    assert a[3]['default'] == '/dev/ttyMEGA' and a[3]['desc'] == 'no description given'
    assert a[4]['default'] == ''
    assert R.launch_arg_kind(a[0]) == 'bool' and R.launch_arg_kind(a[2]) == 'str'
    assert R.parse_show_args('nothing here') == []


def test_parse_help_flags():
    text = 'usage: x [-h] [--confirm] {a,b}\n  --speeds SPEEDS [SPEEDS ...]\n  --no-global  skip\n  -h, --help'
    assert R.parse_help_flags(text) >= {'--confirm', '--speeds', '--no-global', '--help'}


def test_launch_command_and_lock():
    spec = R.LAUNCH_BY_ID['sim']
    assert R.launch_command(spec, {'gui': 'false'}) == ['ros2', 'launch', 'igvc_simulation', 'simulation.launch.py', 'gui:=false']
    assert R.launch_command(spec, {}, lock='/tmp/gz.lock')[:3] == ['flock', '/tmp/gz.lock', 'ros2']
    assert R.poc_bench_command(3, '/tmp/o')[-4:] == ['3', '--headless', '--out', '/tmp/o'][-4:] or R.poc_bench_command(3, '/tmp/o')[2:] == ['3', '--headless', '--out', '/tmp/o']


def test_presets_skip_unknown_arguments():
    ok, skipped = R.apply_preset({'gui': 'false', 'movers_enabled': 'true'}, {'gui', 'rviz'})
    assert ok == {'gui': 'false'} and skipped == ['movers_enabled']
    assert 'PoC run' in R.PRESETS and 'Bench test wheels up' in R.PRESETS and 'Sim' in R.PRESETS


def test_every_launch_file_exists_and_declares_its_preset_args():
    import re
    for spec in R.LAUNCHES:
        assert os.path.exists(os.path.join(ROOT, spec['file'])), spec['file']
    # preset arguments must be declared in the launch file text (a preset never invents an argument)
    for name, per in R.PRESETS.items():
        for lid, vals in per.items():
            text = open(os.path.join(ROOT, R.LAUNCH_BY_ID[lid]['file']), encoding='utf-8').read()
            for arg in vals:
                assert re.search(r"DeclareLaunchArgument\(\s*'%s'" % arg, text) or "'%s'" % arg in text or arg in text, (name, lid, arg)


def test_refuse_second_copy():
    assert R.refuse_second_copy(['pose_estimator_node', 'local_planner_node'], {'local_planner_node', 'x'}) == ['local_planner_node']
    assert R.refuse_second_copy(['a'], set()) == []


def test_node_command_and_params_file(tmp_path):
    pkg, exe = R.node_executable('local_planner_node')
    assert (pkg, exe) == ('igvc_planning', 'local_planner_node')
    assert R.node_executable('lidar_obstacle_node') == ('igvc_perception', 'lidar_obstacle_node')
    path = R.write_params_file('local_planner_node', {'max_v': 0.5, 'corridor_mode': False, 'lane_topic': '/x'}, str(tmp_path))
    params, _ = P.load_profile(path)
    assert params == {'local_planner_node': {'max_v': 0.5, 'corridor_mode': False, 'lane_topic': '/x'}}
    cmd = R.node_command('local_planner_node', path)
    assert cmd[:4] == ['ros2', 'run', 'igvc_planning', 'local_planner_node'] and '--params-file' in cmd and cmd[-1] == path
    for n in {p.node for p in C.CATALOG}:
        pk, ex = R.node_executable(n)
        assert os.path.isdir(os.path.join(ROOT, 'src', pk)), n


def test_build_command_motor_and_flow():
    c = R.CALIB_BY_ID['motor']
    argv = R.build_command(c, {'--speeds': '0.1 0.2', '--duration': '4.0'}, 'straight')
    assert argv[2:] == ['--confirm', 'straight', '--speeds', '0.1', '0.2', '--duration', '4.0']
    assert R.build_command(c, {}, 'step')[2:] == ['--confirm', 'step', '--w', '0.8', '--duration', '3.0']
    with pytest.raises(ValueError):
        R.build_command(c, {'--duration': 'abc'}, 'spin')
    f = R.CALIB_BY_ID['flow']
    assert R.build_command(f, {'__positional__': 'real', '--distance': '6.0'})[2:5] == ['real', '--distance', '6.0']
    q = R.CALIB_BY_ID['qos']
    with pytest.raises(ValueError):
        R.build_command(q, {'--topic': ' '})
    assert R.build_command(q, {'--topic': '/scan'})[2:] == ['--topic', '/scan', '--wait', '5.0']
    t = R.CALIB_BY_ID['tf']
    assert '--no-global' in R.build_command(t, {'--no-global': True})
    assert '--no-global' not in R.build_command(t, {'--no-global': False})
    o = R.CALIB_BY_ID['odom']
    assert '--wait-secs' not in R.build_command(o, {})
    assert R.build_command(o, {'--wait-secs': '30'})[-2:] == ['--wait-secs', '30']


MOTOR_OUT = """
 v_cmd[m/s]  dist[m]  v_meas[m/s]  gain k   V_batt[V]  mean|yaw rate|[rad/s]
      0.10    0.380        0.095   0.950      12.10    0.0021
Mean gain k = 0.912  -> pose_estimator_node motor_gain (at the V_batt above; nominal_voltage 12 V)
"""
STEP_OUT = """ w_cmd[rad/s]  final yaw rate[rad/s]  time to 63 %[s]
        0.80                  0.700  0.310
Motor lag estimate motor_tau = 0.310 s (includes IMU and serial latency; repeat 3 times and average)
"""
FLOW_OUT = """run 1: true 6.000 m, flow 6.090 m, scale 1.0150, coverage 98 %
flow_scale_init: 1.0150   (spread 0.0040 over 3 run(s))
"""


def test_parse_results_from_real_output_formats():
    r = R.parse_results(R.CALIB_BY_ID['motor'], MOTOR_OUT)
    assert r == [{'label': 'motor_gain', 'value': 0.912, 'targets': [('pose_estimator_node', 'motor_gain'), ('slip_detector_node', 'motor_gain')]}]
    r = R.parse_results(R.CALIB_BY_ID['motor'], STEP_OUT)
    assert r[0]['label'] == 'motor_tau' and r[0]['value'] == 0.31
    r = R.parse_results(R.CALIB_BY_ID['flow'], FLOW_OUT)
    assert r[0]['label'] == 'flow_scale_init' and r[0]['value'] == 1.015 and r[0]['targets'] == [('pose_estimator_node', 'flow_scale_init')]
    assert R.parse_results(R.CALIB_BY_ID['motor'], 'no result here') == []
    # the last match wins
    assert R.parse_results(R.CALIB_BY_ID['flow'], 'flow_scale_init: 1.0\nflow_scale_init: 1.2\n')[0]['value'] == 1.2
    # every target of a result is a catalogued parameter
    for c in R.CALIB:
        for _, label, targets in c.get('results', []):
            for t in targets:
                assert t in C.CATALOG_BY_KEY, t


def test_result_formats_match_the_scripts_source():
    """The regular expressions were written from the print statements of the scripts: check that those statements still exist."""
    assert 'Mean gain k = %.3f' in open(os.path.join(ROOT, 'tools/calibration/motor_calibration.py')).read()
    assert 'motor_tau = %.3f s' in open(os.path.join(ROOT, 'tools/calibration/motor_calibration.py')).read()
    assert 'flow_scale_init: {med:.4f}' in open(os.path.join(ROOT, 'tools/validation/robust/flow_calib.py')).read()


def test_registry_scripts_exist_and_flags_are_in_help():
    pytest.importorskip('rclpy')
    for c in R.CALIB:
        path = R.script_path(c)
        assert os.path.exists(path), path
        texts = []
        subs = sorted(c['sub']) if 'sub' in c else [None]
        out = subprocess.run(['python3', path, '--help'], capture_output=True, text=True, timeout=60).stdout
        texts.append(out)
        for s in subs:
            if s:
                texts.append(subprocess.run(['python3', path, s, '--help'], capture_output=True, text=True, timeout=60).stdout)
            have = R.parse_help_flags('\n'.join(texts))
            want = set(c.get('pre', [])) | R.fixed_flags(c) | {f['flag'] for f in R.fields_for(c, s)}
            assert want <= have, '%s %s: the script does not list %s' % (c['id'], s, sorted(want - have))


def test_defaults_equal_the_argparse_defaults_of_motor_and_flow():
    src = open(os.path.join(ROOT, 'tools/calibration/motor_calibration.py')).read()
    assert "default=[0.1, 0.2, 0.3]" in src and "default=4.0" in src and "default=3.0" in src and "default=0.8" in src
    assert R.CALIB_BY_ID['motor']['sub']['straight'][0]['default'] == '0.1 0.2 0.3'
    assert R.CALIB_BY_ID['motor']['sub']['step'][1]['default'] == '3.0'
    f = open(os.path.join(ROOT, 'tools/validation/robust/flow_calib.py')).read()
    assert "'--distance', type=float, default=6.0" in f and "'--runs', type=int, default=3" in f


def test_guide_command_for_the_step_test_uses_the_real_flag():
    import tuner_steps as S
    step = [c for s in S.STEPS for c in s['commands'] if c.get('sub') == 'step'][0]
    assert '--w 0.8' in step['command'] and '--speed' not in step['command']


# ---------------------------------------------------------------- process group and stop sequence (QProcess)
qt = pytest.importorskip('PyQt5.QtWidgets')
os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')


def _app():
    from PyQt5 import QtWidgets
    return QtWidgets.QApplication.instance() or QtWidgets.QApplication(['t'])


def _wait(app, cond, timeout):
    end = time.time() + timeout
    while time.time() < end:
        app.processEvents()
        if cond():
            return True
        time.sleep(0.02)
    return False


def _group_pids(pgid):
    return subprocess.run(['pgrep', '-g', str(pgid)], capture_output=True, text=True).stdout.split()


def test_managed_process_streams_output_and_exit_code():
    import tuner_run_qt as Q
    app = _app()
    lines = []
    mp = Q.ManagedProcess('t', ['python3', '-c', 'print("hello"); print("[FAIL] x"); import sys; sys.exit(1)'], 'script', plan=[('SIGTERM', 0.0)])
    mp.output.connect(lambda l, k: lines.append((l, k)))
    assert mp.start()
    assert _wait(app, lambda: mp.code is not None, 15)
    assert mp.code == 1
    kinds = dict(lines)
    assert kinds.get('hello') == 'info' and kinds.get('[FAIL] x') == 'fail'     # not buffered: PYTHONUNBUFFERED is set
    assert R.exit_text(mp.code)[0] == 'FAIL (1)'


def test_managed_process_own_group_and_stop_escalation(tmp_path):
    """The child ignores SIGINT and SIGTERM and has a child of its own: the plan must reach SIGKILL and leave nothing in the group."""
    import tuner_run_qt as Q
    app = _app()
    script = tmp_path / 'stubborn.py'
    script.write_text('import signal, subprocess, sys, time\nsignal.signal(signal.SIGINT, signal.SIG_IGN)\nsignal.signal(signal.SIGTERM, signal.SIG_IGN)\n'
                      'subprocess.Popen(["sleep", "60"])\nprint("ready", flush=True)\ntime.sleep(60)\n')
    mp = Q.ManagedProcess('stubborn', ['python3', str(script)], 'launch', plan=[('SIGINT', 0.0), ('SIGTERM', 0.6), ('SIGKILL', 0.6)])
    assert mp.start()
    assert _wait(app, lambda: 'ready' in mp.output_text, 15)
    pgid = mp.pid
    assert os.getpgid(pgid) == pgid and pgid != os.getpgrp()          # its own process group
    assert len(_group_pids(pgid)) >= 2                                 # python + its sleep child
    mp.stop()
    assert _wait(app, lambda: not mp.alive(), 15)
    assert mp.signals_sent == ['SIGINT', 'SIGTERM', 'SIGKILL']
    assert _group_pids(pgid) == []
    assert mp.stopped and R.exit_text(mp.code, mp.stopped)[0].startswith('STOPPED')


def test_stop_stays_in_the_group_and_stops_on_sigint():
    import tuner_run_qt as Q
    app = _app()
    bystander = subprocess.Popen(['sleep', '30'])                      # a process of the test (own group is the test's): must survive
    try:
        mp = Q.ManagedProcess('sleeper', ['python3', '-c', 'import time; print("up", flush=True); time.sleep(60)'], 'launch')
        assert mp.start()
        assert _wait(app, lambda: 'up' in mp.output_text, 15)
        mp.stop()
        assert _wait(app, lambda: not mp.alive(), 15)
        assert mp.signals_sent == ['SIGINT']                           # a clean script ends on the first signal
        assert bystander.poll() is None
    finally:
        bystander.kill()
        bystander.wait()


def test_stdin_and_prompt_flush():
    import tuner_run_qt as Q
    app = _app()
    mp = Q.ManagedProcess('ask', ['python3', '-c', 'x = input("Measured distance: "); print("got", float(x) * 2)'], 'script', plan=[('SIGTERM', 0.0)])
    assert mp.start()
    assert _wait(app, lambda: any('[waiting for input]' in l for l in mp.output_text), 10)
    mp.write_line('1.5')
    assert _wait(app, lambda: mp.code is not None, 10)
    assert 'got 3.0' in mp.output_text and mp.code == 0


def test_camera_calibration_buttons():
    ids = ['cam_top_intrinsics', 'cam_bottom_intrinsics', 'cam_top_mount', 'cam_bottom_mount']
    for i in ids:
        c = R.CALIB_BY_ID[i]
        assert c['howto'] and c['preview'].startswith('/tmp/igvc_calib_') and not c['moves']
    a = R.build_command(R.CALIB_BY_ID['cam_bottom_intrinsics'], {})
    assert a[1].endswith('tools/calibration/camera_intrinsics.py') and a[2:4] == ['--camera', 'bottom'] and '--square' in a
    with pytest.raises(ValueError):
        R.build_command(R.CALIB_BY_ID['cam_top_mount'], {})          # --board-x is required
    m = R.build_command(R.CALIB_BY_ID['cam_top_mount'], {'--board-x': '1.5'})
    assert m[2:4] == ['--camera', 'top'] and m[m.index('--board-x') + 1] == '1.5'
    out = 'x\n  camera_down_z: 0.298\n  camera_down_pitch: 0.6150      # rad = 35.2 deg nose down\n'
    r = {x['label']: x['value'] for x in R.parse_results(R.CALIB_BY_ID['cam_bottom_mount'], out)}
    assert r == {'down cam height z': 0.298, 'down cam pitch (rad)': 0.615}
    assert R.parse_results(R.CALIB_BY_ID['cam_bottom_intrinsics'], '  camera_down_hfov: 1.3012   # rad')[0]['targets'] == [('lane_estimator_node', 'down_hfov')]
    # the printed paste lines of the scripts still match what the registry parses
    assert "'  %sz: %.3f'" in open(os.path.join(ROOT, 'tools/calibration/camera_mount.py')).read()
    assert "'  %shfov: %.4f" in open(os.path.join(ROOT, 'tools/calibration/camera_intrinsics.py')).read()
