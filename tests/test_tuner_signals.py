"""The GUI must end when it gets SIGTERM (timeout sends it) or SIGINT, also in a test mode."""
import os
import signal
import subprocess
import sys
import time

import pytest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
GUI = os.path.join(ROOT, 'tools', 'tuning', 'igvc_tuner_gui.py')

pytest.importorskip('rclpy')
pytest.importorskip('PyQt5')


def _run(sig, extra=()):
    env = dict(os.environ, QT_QPA_PLATFORM='offscreen', ROS_DOMAIN_ID='81')
    p = subprocess.Popen([sys.executable, GUI] + list(extra), env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        time.sleep(5.0)                       # the window is up and the event loop runs
        assert p.poll() is None, 'the GUI ended by itself: %s' % p.stdout.read()[-300:]
        t0 = time.time()
        p.send_signal(sig)
        p.wait(timeout=8)
        return p.returncode, time.time() - t0
    finally:
        if p.poll() is None:
            os.killpg(p.pid, signal.SIGKILL)       # only the test's own process group
            p.wait()


def test_sigterm_ends_the_app_within_5_seconds():
    code, dt = _run(signal.SIGTERM)
    assert dt < 5.0, dt
    assert code in (0, 143), code


def test_sigint_ends_the_app():
    code, dt = _run(signal.SIGINT)
    assert dt < 5.0 and code in (0, 143, 130), (code, dt)


def test_sigterm_ends_the_selftest_mode_too():
    # the selftest waits for nodes that do not exist: it must still quit on SIGTERM
    code, dt = _run(signal.SIGTERM, ['--selftest', '--expect', 'no_such_node'])
    assert dt < 5.0, dt
