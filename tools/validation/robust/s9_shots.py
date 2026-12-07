"""Usage: s9_shots.py OUT PERIOD [eNN]. Every PERIOD s: put the Gazebo GUI camera behind the rover and save a GUI screenshot into
OUT/eNN/shots/ (eNN omitted = the newest e?? dir in OUT). Needs `gz` on PATH (source the ROS setup files first). Runs until killed
(s9_batch.py starts it per env and stops it by PID)."""
import os, glob, math, re, subprocess, sys, time, shutil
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


def rover_pose():
    """(x, y, z, yaw) of the rover from Gazebo ground truth (/world/igvc_arena/dynamic_pose/info, world frame), or None."""
    try:
        out = subprocess.run(['gz', 'topic', '-e', '-n', '1', '-t', '/world/igvc_arena/dynamic_pose/info'], env=env,
                             capture_output=True, text=True, timeout=5).stdout
    except Exception:
        return None
    i = out.find('name: "igvc_rover"')
    if i < 0:
        return None
    blk = out[i:i + 600]
    def num(sub, key, default=0.0):
        m = re.search(sub + r'\s*\{[^}]*?\b' + key + r':\s*(-?[0-9.eE+-]+)', blk)
        return float(m.group(1)) if m else default
    qx, qy, qz, qw = num('orientation', 'x'), num('orientation', 'y'), num('orientation', 'z'), num('orientation', 'w', 1.0)
    yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    return num('position', 'x'), num('position', 'y'), num('position', 'z'), yaw


def camera_behind(x, y, z, yaw, back=4.5, up=3.2, pitch=0.55):
    """/gui/move_to/pose request (gz.msgs.GUICamera): camera `back` m behind and `up` m above the rover, looking down `pitch` rad.
    /gui/follow returned true in Harmonic but never moved the camera (S9 2026-12-03), so the pose is set on every shot."""
    cx, cy, cz = x - back * math.cos(yaw), y - back * math.sin(yaw), max(up, z + up)
    cr, sr = 1.0, 0.0
    cp, sp, cyw, syw = math.cos(pitch / 2), math.sin(pitch / 2), math.cos(yaw / 2), math.sin(yaw / 2)
    qw, qx, qy, qz = cr * cp * cyw + sr * sp * syw, sr * cp * cyw - cr * sp * syw, cr * sp * cyw + sr * cp * syw, cr * cp * syw - sr * sp * cyw
    return (f'pose: {{position: {{x: {cx:.3f}, y: {cy:.3f}, z: {cz:.3f}}}, '
            f'orientation: {{x: {qx:.5f}, y: {qy:.5f}, z: {qz:.5f}, w: {qw:.5f}}}}}')


last_env, followed = None, False
while True:
    dirs = [os.path.join(OUT, ONLY)] if ONLY else sorted(glob.glob(os.path.join(OUT, 'e[0-9][0-9]')), key=os.path.getmtime)
    if dirs and os.path.isdir(dirs[-1]):
        cur = dirs[-1]
        if cur != last_env:
            last_env, followed, t0 = cur, False, time.time()
        d = os.path.join(cur, 'shots'); os.makedirs(d, exist_ok=True)
        rp = rover_pose()
        if rp is None:
            print(time.strftime('%H:%M:%S'), os.path.basename(cur), 'skip: no rover pose yet', flush=True)
            time.sleep(1.0)
            continue
        r_move = svc('/gui/move_to/pose', camera_behind(*rp), 'gz.msgs.GUICamera')
        followed = 'true' in r_move
        if not followed:
            print(time.strftime('%H:%M:%S'), os.path.basename(cur), 'skip: camera move_to failed:', r_move, flush=True)
            time.sleep(1.0)
            continue
        time.sleep(0.9)                  # let /gui/move_to/pose finish smoothly (~0.5 s) before capturing
        before = set(os.listdir(PIC)) if os.path.isdir(PIC) else set()
        r = svc('/gui/screenshot', f'data: "{d}"')
        time.sleep(1.2)
        # the plugin saves to the given dir; older versions ignore it and use ~/.gz/gui/pictures
        if os.path.isdir(PIC):
            for f in set(os.listdir(PIC)) - before:
                shutil.move(os.path.join(PIC, f), os.path.join(d, f't{time.time() - t0:04.0f}_{f}'))
        print(time.strftime('%H:%M:%S'), os.path.basename(cur), 'follow', followed, 'shot', r, flush=True)
    time.sleep(PERIOD)
