"""Usage: s9_shots.py OUT PERIOD [eNN]. Every PERIOD s: make the Gazebo GUI follow the rover and save a GUI screenshot into
OUT/eNN/shots/ (eNN omitted = the newest e?? dir in OUT). Needs `gz` on PATH (source the ROS setup files first). Runs until killed
(s9_batch.py starts it per env and stops it by PID)."""
import os, glob, subprocess, sys, time, shutil
OUT = sys.argv[1]; PERIOD = float(sys.argv[2]) if len(sys.argv) > 2 else 20.0
ONLY = sys.argv[3] if len(sys.argv) > 3 else None
env = dict(os.environ, GZ_PARTITION=os.environ.get('IGVC_GZ_PARTITION', 'robust_tests'))
PIC = os.path.expanduser('~/.gz/gui/pictures')


def svc(name, req, reqtype='gz.msgs.StringMsg', reptype='gz.msgs.Boolean'):
    try:
        return subprocess.run(['gz', 'service', '-s', name, '--reqtype', reqtype, '--reptype', reptype, '--timeout', '3000',
                               '--req', req], env=env, capture_output=True, text=True, timeout=10).stdout.strip()
    except Exception as e:
        return str(e)


last_env, followed = None, False
while True:
    dirs = [os.path.join(OUT, ONLY)] if ONLY else sorted(glob.glob(os.path.join(OUT, 'e[0-9][0-9]')), key=os.path.getmtime)
    if dirs and os.path.isdir(dirs[-1]):
        cur = dirs[-1]
        if cur != last_env:
            last_env, followed, t0 = cur, False, time.time()
        d = os.path.join(cur, 'shots'); os.makedirs(d, exist_ok=True)
        if not followed:
            r = svc('/gui/follow', 'data: "igvc_rover"')
            svc('/gui/follow/offset', 'x: -3.5, y: 0.0, z: 2.5', 'gz.msgs.Vector3d')
            followed = 'true' in r
        before = set(os.listdir(PIC)) if os.path.isdir(PIC) else set()
        r = svc('/gui/screenshot', f'data: "{d}"')
        time.sleep(1.5)
        # the plugin saves to the given dir; older versions ignore it and use ~/.gz/gui/pictures
        if os.path.isdir(PIC):
            for f in set(os.listdir(PIC)) - before:
                shutil.move(os.path.join(PIC, f), os.path.join(d, f't{time.time() - t0:04.0f}_{f}'))
        print(time.strftime('%H:%M:%S'), os.path.basename(cur), 'follow', followed, 'shot', r, flush=True)
    time.sleep(PERIOD)
