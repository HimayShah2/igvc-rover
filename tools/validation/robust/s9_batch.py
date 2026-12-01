#!/usr/bin/env python3
"""Unattended S9 batch with the Gazebo GUI: screenshots, one video and a contact sheet per env, then the failure report.

  source /opt/ros/jazzy/setup.bash; source install/setup.bash
  python3 tools/validation/robust/s9_batch.py e00 e01 ... --out /tmp/claude-1000/s9_batch [--period 6] [--fps 6] [--no-lane]

Per env (sequential, each under the Gazebo lock /tmp/claude-1000/gz.lock): start s9_shots.py (follow camera + screenshots), run
`s9_envs.py --gui eNN`, stop the watcher, then write OUT/eNN/run.mp4 and OUT/eNN/contact.png. At the end: s9_failure_report.py OUT.
S9_LANE_ESTIMATOR=1 is set unless --no-lane (so lane_estimator_node runs and /lane_offset_v2 reaches the planner).

run.mp4 is built from the screenshots (cv2, mp4v): the stock VideoRecorder GUI plugin has no service or topic to start it, only a
QML button and a save dialog, so it cannot run unattended. Only PIDs started here are signalled (never pkill/killall).
"""
import fcntl, glob, os, re, shutil, signal, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
LOCK = '/tmp/claude-1000/gz.lock'
GUI_CONFIG = os.path.join(REPO, 'src', 'igvc_simulation', 'config', 'gui_record.config')
RUN_TIMEOUT = 4600          # s_envs.py runs the mission under `timeout 4000`; this is only the outer safety net


def log(fh, msg):
    line = time.strftime('%H:%M:%S ') + msg
    print(line, flush=True)
    fh.write(line + '\n'); fh.flush()


def stop_group(p, grace=8):
    """Stop a process group we started (SIGINT, then SIGTERM, then SIGKILL)."""
    if p is None or p.poll() is not None:
        return
    for sg, wait in ((signal.SIGINT, grace), (signal.SIGTERM, 4), (signal.SIGKILL, 2)):
        try:
            os.killpg(p.pid, sg)
        except (ProcessLookupError, PermissionError):
            return
        try:
            p.wait(timeout=wait)
            return
        except subprocess.TimeoutExpired:
            pass


def shot_files(d):
    fs = [f for f in glob.glob(os.path.join(d, '*')) if f.lower().endswith(('.png', '.jpg', '.jpeg'))]
    return sorted(fs, key=lambda f: (os.path.getmtime(f), f))


def make_video(shots, path, fps):
    import cv2
    first = cv2.imread(shots[0])
    h, w = first.shape[:2]
    vw = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*'mp4v'), fps, (w, h))
    n = 0
    for f in shots:
        im = cv2.imread(f)
        if im is None:
            continue
        if im.shape[:2] != (h, w):
            im = cv2.resize(im, (w, h))
        vw.write(im); n += 1
    vw.release()
    return n


def make_contact(shots, path, cols=4, rows=6, tw=360):
    from PIL import Image, ImageDraw
    pick = shots if len(shots) <= cols * rows else [shots[round(i * (len(shots) - 1) / (cols * rows - 1))] for i in range(cols * rows)]
    ims = [Image.open(f).convert('RGB') for f in pick]
    th = round(tw * ims[0].height / ims[0].width)
    nrows = (len(ims) + cols - 1) // cols
    sheet = Image.new('RGB', (cols * tw, nrows * th), (20, 20, 20))
    dr = ImageDraw.Draw(sheet)
    for i, im in enumerate(ims):
        x, y = (i % cols) * tw, (i // cols) * th
        sheet.paste(im.resize((tw, th)), (x, y))
        dr.text((x + 4, y + 4), os.path.basename(pick[i])[:24], fill=(255, 255, 0))
    sheet.save(path)


def run_env(eid, out, period, fps, lane, bl):
    d = os.path.join(out, eid)
    os.makedirs(os.path.join(d, 'shots'), exist_ok=True)
    env = dict(os.environ, IGVC_SIM_GUI_CONFIG=GUI_CONFIG)
    if lane:
        env['S9_LANE_ESTIMATOR'] = '1'
    with open(LOCK, 'a') as lk:
        log(bl, f'{eid}: waiting for the Gazebo lock')
        fcntl.flock(lk, fcntl.LOCK_EX)
        watcher = run = None
        t0 = time.time()
        try:
            wlog = open(os.path.join(d, 'shots.log'), 'w')
            watcher = subprocess.Popen([sys.executable, os.path.join(HERE, 's9_shots.py'), out, str(period), eid], env=env,
                                       stdout=wlog, stderr=subprocess.STDOUT, start_new_session=True)
            log(bl, f'{eid}: start (watcher pid {watcher.pid})')
            run = subprocess.Popen([sys.executable, os.path.join(HERE, 's9_envs.py'), '--gui', eid, '--out', out], env=env,
                                   stdout=open(os.path.join(d, 'batch_run.txt'), 'w'), stderr=subprocess.STDOUT, start_new_session=True)
            log(bl, f'{eid}: s9_envs pid {run.pid}')
            try:
                rc = run.wait(timeout=RUN_TIMEOUT)
            except subprocess.TimeoutExpired:
                log(bl, f'{eid}: outer timeout, stopping pid {run.pid}')
                stop_group(run); rc = 'timeout'
            log(bl, f'{eid}: s9_envs finished rc={rc} after {time.time() - t0:.0f}s')
        finally:
            stop_group(watcher)
            stop_group(run)
            fcntl.flock(lk, fcntl.LOCK_UN)
    shots = shot_files(os.path.join(d, 'shots'))
    log(bl, f'{eid}: {len(shots)} shots')
    if shots:
        try:
            n = make_video(shots, os.path.join(d, 'run.mp4'), fps)
            log(bl, f'{eid}: run.mp4 {n} frames @ {fps} fps')
        except Exception as ex:
            log(bl, f'{eid}: video failed: {ex!r}')
        try:
            make_contact(shots, os.path.join(d, 'contact.png'))
            log(bl, f'{eid}: contact.png written')
        except Exception as ex:
            log(bl, f'{eid}: contact sheet failed: {ex!r}')
    try:
        m = re.search(r'^.*\[(PASS|FAIL|SKIPPED)\] full mission: .*$', open(os.path.join(d, 'out.txt')).read(), re.M)
        log(bl, f'{eid}: verdict: {m.group(0) if m else "NO RESULT"}')
    except OSError:
        log(bl, f'{eid}: verdict: no out.txt')


def main():
    a = sys.argv[1:]
    def opt(name, default):
        return a[a.index(name) + 1] if name in a else default
    out = os.path.abspath(opt('--out', '/tmp/claude-1000/s9_batch'))
    period, fps = float(opt('--period', 6)), float(opt('--fps', 6))
    lane = '--no-lane' not in a
    ids = [x for x in a if re.fullmatch(r'e\d\d', x)]
    if not ids:
        sys.exit(__doc__)
    if not shutil.which('gz') or not shutil.which('ros2'):
        sys.exit('gz / ros2 not on PATH: source /opt/ros/jazzy/setup.bash and install/setup.bash first')
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, 'batch.log'), 'a') as bl:
        log(bl, f'batch {ids} out={out} period={period}s lane_estimator={lane}')
        for eid in ids:
            try:
                run_env(eid, out, period, fps, lane, bl)
            except BaseException as ex:          # one env must never stop the batch (Ctrl-C does)
                log(bl, f'{eid}: runner error {ex!r}')
                if isinstance(ex, KeyboardInterrupt):
                    break
        try:
            sys.path.insert(0, HERE)
            import s9_failure_report
            s9_failure_report.main(out)
            log(bl, 'failure report written')
        except Exception as ex:
            log(bl, f'failure report failed: {ex!r}')


if __name__ == '__main__':
    main()
