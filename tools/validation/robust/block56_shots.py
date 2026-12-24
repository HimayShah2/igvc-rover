"""Usage: block56_shots.py DIR PERIOD (copy of comp_shots.py with the Block 5 / 6 field overview). Every PERIOD s save a Gazebo GUI screenshot into DIR (/gui/screenshot service), alternating a view behind the rover
and a top-down overview of the whole field. Runs until killed (comp_bench.py stops it by PID)."""
import math, os, re, shutil, subprocess, sys, time
D, PERIOD = sys.argv[1], float(sys.argv[2]) if len(sys.argv) > 2 else 15.0
env = dict(os.environ, GZ_PARTITION=os.environ.get('IGVC_GZ_PARTITION', 'robust_tests'))
PIC = os.path.expanduser('~/.gz/gui/pictures')
os.makedirs(D, exist_ok=True)


def svc(name, req, reqtype='gz.msgs.StringMsg'):
    try:
        return subprocess.run(['gz', 'service', '-s', name, '--reqtype', reqtype, '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', req], env=env,
                              capture_output=True, text=True, timeout=10).stdout.strip()
    except Exception as e:
        return str(e)


def rover_pose():
    try:
        out = subprocess.run(['gz', 'topic', '-e', '-n', '1', '-t', '/world/igvc_arena/dynamic_pose/info'], env=env, capture_output=True, text=True, timeout=5).stdout
    except Exception:
        return None
    i = out.find('name: "igvc_rover"')
    if i < 0:
        return None
    blk = out[i:i + 600]
    def num(sub, key, d=0.0):
        m = re.search(sub + r'\s*\{[^}]*?\b' + key + r':\s*(-?[0-9.eE+-]+)', blk)
        return float(m.group(1)) if m else d
    qx, qy, qz, qw = (num('orientation', k, 1.0 if k == 'w' else 0.0) for k in 'xyzw')
    return num('position', 'x'), num('position', 'y'), num('position', 'z'), math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))


def pose_req(cx, cy, cz, yaw, pitch):
    cp, sp, cyw, syw = math.cos(pitch / 2), math.sin(pitch / 2), math.cos(yaw / 2), math.sin(yaw / 2)
    return (f'pose: {{position: {{x: {cx:.3f}, y: {cy:.3f}, z: {cz:.3f}}}, orientation: {{x: {-syw * sp:.5f}, y: {cyw * sp:.5f}, z: {syw * cp:.5f}, w: {cyw * cp:.5f}}}}}')


k = 0
while True:
    rp = rover_pose()
    if rp is not None:
        if k % 2 == 0:
            x, y, z, yaw = rp
            req = pose_req(x - 4.5 * math.cos(yaw), y - 4.5 * math.sin(yaw), 3.2, yaw, 0.55)
            tag = 'follow'
        else:
            req = pose_req(5.5, 0.0, 17.0, 0.0, 1.5)
            tag = 'overview'
        r = svc('/gui/move_to/pose', req, 'gz.msgs.GUICamera')
        time.sleep(1.2)
        before = set(os.listdir(PIC)) if os.path.isdir(PIC) else set()
        mine = set(os.listdir(D))
        svc('/gui/screenshot', f'data: "{D}"')
        time.sleep(1.2)
        if set(os.listdir(D)) - mine:            # the GUI wrote into D: rename only these, never touch the shared pictures folder
            for f in set(os.listdir(D)) - mine:
                os.rename(os.path.join(D, f), os.path.join(D, f'{tag}_{time.strftime("%H%M%S")}_{f}'))
        elif os.path.isdir(PIC):
            for f in set(os.listdir(PIC)) - before:
                shutil.move(os.path.join(PIC, f), os.path.join(D, f'{tag}_{time.strftime("%H%M%S")}_{f}'))
        print(time.strftime('%H:%M:%S'), tag, r, flush=True)
        k += 1
    time.sleep(PERIOD)
