"""Shared harness for the robust stage tests.

* Launches headless Gazebo Harmonic (+ optional autonomy nodes) on a private ROS domain.
* Ground truth comes from Gazebo itself (/world/igvc_arena/dynamic_pose/info), never from the
  nodes under test.
* Only processes started here (and their descendants) are ever signalled; no pattern kills.
"""
import json, math, os, signal, subprocess, threading, time
import psutil

WORLD = 'igvc_arena'
DOMAIN = os.environ.get('IGVC_TEST_DOMAIN', '43')          # override to run beside another test session
PARTITION = os.environ.get('IGVC_GZ_PARTITION', 'robust_tests')
TAG = 'igvc_robust_%d' % os.getpid()   # unique per harness run; used to find processes this harness started
STACK = [
    ('igvc_localization', 'pose_estimator_node'), ('igvc_localization', 'checkpoint_correction_node'),
    ('igvc_perception', 'lidar_obstacle_node'), ('igvc_perception', 'dynamic_obstacle_node'),
    ('igvc_perception', 'camera_node'), ('igvc_planning', 'local_planner_node'),
    ('igvc_control', 'arm_ik_solver_node'), ('igvc_control', 'arm_manipulator_node'),
    # the rover always runs the camera lane estimator (simulation.launch.py too): without it the planner has no lane edge and
    # drives over the tape (2026-12-03). A lane-cue-OFF baseline passes skip=('lane_estimator_node',).
    ('igvc_perception', 'lane_estimator_node'),
]


ARM_NODES = ('arm_ik_solver_node', 'arm_manipulator_node')


def arm_on():
    """IGVC_ARM=1 = the arm is fitted (arm nodes run, arm_enabled:=true). Default 0 = PoC round, no arm."""
    return os.environ.get('IGVC_ARM', '0') == '1'


def down_camera_on():
    """IGVC_DOWN_CAMERA=0 = the lane cue reads the main camera (down_camera:=false). Default 1 = the downward front camera (added 2026-12-07)."""
    return os.environ.get('IGVC_DOWN_CAMERA', '1') != '0'


DOWN_NODE_PARAMS = {'lane_estimator_node': ['down_camera:=true'], 'local_planner_node': ['tape_view_down:=true'], 'camera_node': ['lane_enabled:=false']}


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class GroundTruth:
    """Subscribes to Gazebo's dynamic pose stream and keeps the latest pose of every entity."""
    def __init__(self):
        from gz.transport13 import Node
        from gz.msgs10.pose_v_pb2 import Pose_V
        self.poses = {}
        self.lock = threading.Lock()
        self.node = Node()
        self.node.subscribe(Pose_V, f'/world/{WORLD}/dynamic_pose/info', self._cb)

    def _cb(self, msg):
        with self.lock:
            for p in msg.pose:
                self.poses[p.name] = (p.position.x, p.position.y, p.position.z, yaw_of(p.orientation),
                                      p.orientation)

    def get(self, name):
        with self.lock:
            return self.poses.get(name)

    def link_world(self, model, link):
        """World pose (x, y, z) of a link. Gazebo's dynamic_pose stream gives link poses RELATIVE to their parent model."""
        m, l = self.get(model), self.get(link)
        if m is None or l is None: return None
        c, s = math.cos(m[3]), math.sin(m[3])
        return (m[0] + c * l[0] - s * l[1], m[1] + s * l[0] + c * l[1], m[2] + l[2])

    def names(self):
        with self.lock:
            return sorted(self.poses)


class Sim:
    def __init__(self, stack=True, log_dir=None, extra_env=None, world_file=None, node_params=None, extra_nodes=(), skip=()):
        self.extra_nodes = [q for q in extra_nodes if q not in STACK]      # already in the stack: start once
        self.skip = set(skip) | (set() if arm_on() else set(ARM_NODES))               # executables of STACK that must not start (a test that drives /cmd_vel itself skips local_planner_node)
        self.node_params = {k: list(v) for k, v in (node_params or {}).items()}
        # the harness reseeds the estimator after every teleport (checkpoint_id 99), which the estimator only accepts in test_mode
        self.node_params.setdefault('pose_estimator_node', []).append('test_mode:=true')
        if arm_on():       # arm_enabled defaults to false in every node
            for exe in ('task_state_machine_node', 'camera_node'):
                self.node_params.setdefault(exe, []).append('arm_enabled:=true')
        # IGVC_TEST_SPEED_SOURCE=flow|fused switches the estimator's speed source for any suite. Unset = the default (flow).
        # There are no wheel encoders (2026-12-03).
        ss = os.environ.get('IGVC_TEST_SPEED_SOURCE')
        if ss:
            self.node_params['pose_estimator_node'].append(f'speed_source:={ss}')
        self.stack, self.procs, self.log_dir, self.world_file = stack, [], log_dir, world_file
        self.env = os.environ.copy()
        # the server (physics + camera + gpu_lidar) always renders in software: on the Intel GPU every gpu_lidar ray read
        # range_min (0.15 m) and the rover drove blind (2026-12-01). The GUI window is a separate client (start()).
        self.gui_env = dict(os.environ, ROS_DOMAIN_ID=DOMAIN, GZ_PARTITION=PARTITION)
        self.env.update({'ROS_DOMAIN_ID': DOMAIN, 'GZ_PARTITION': PARTITION, 'LIBGL_ALWAYS_SOFTWARE': '1',
                         'GALLIUM_DRIVER': 'llvmpipe', 'MESA_GL_VERSION_OVERRIDE': '3.3'})
        self.env['IGVC_ROBUST_TAG'] = TAG
        # The downward flow sensor (MTF-02P) gives the pose its ground speed (speed_source 'flow'). IGVC_SIM_FLOW=0 turns it off.
        self.env['IGVC_SIM_FLOW'] = os.environ.get('IGVC_SIM_FLOW', '1')
        self.env.update(extra_env or {})
        os.environ['GZ_PARTITION'] = PARTITION
        os.environ['ROS_DOMAIN_ID'] = DOMAIN
        self.gt = None

    def _spawn(self, cmd, tag):
        out = open(os.path.join(self.log_dir, tag + '.log'), 'w') if self.log_dir else subprocess.DEVNULL
        p = subprocess.Popen(cmd, env=self.env, stdout=out, stderr=subprocess.STDOUT, start_new_session=True)
        self.procs.append(p)
        return p

    def start(self, timeout=90):
        import signal
        for sg in (signal.SIGINT, signal.SIGTERM):      # make Ctrl-C / kill tear the simulation down instead of leaking it
            signal.signal(sg, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
        self._spawn(['ros2', 'launch', 'igvc_simulation', 'simulation.launch.py', 'gui:=false', 'start_stack:=false',
                     # IGVC_MOVER_DRIVER=1: the world's <igvc:patrol> movers are moved by igvc_simulation mover_driver (kinematic, sim clock);
                     # default off: the suites move their cylinders themselves
                     'mover_driver:=' + ('true' if os.environ.get('IGVC_MOVER_DRIVER') == '1' else 'false'), f'arm_enabled:={"true" if arm_on() else "false"}', f'down_camera:={"true" if down_camera_on() else "false"}']
                    + ([f'world_file:={self.world_file}'] if self.world_file else []), 'sim')
        if os.environ.get('IGVC_SIM_GUI') == '1':
            # IGVC_SIM_GUI=1: a Gazebo window for visual runs, as its own client on the hardware GPU (forced llvmpipe made
            # gz-gui segfault in Mesa EGL on Wayland). It only views; sensors stay in the software-rendered server.
            env, self.env = self.env, dict(self.gui_env, IGVC_ROBUST_TAG=TAG)
            gui_cmd = ['gz', 'sim', '-g', '--force-version', '8']
            if os.environ.get('IGVC_SIM_GUI_CONFIG'):       # e.g. src/igvc_simulation/config/gui_record.config (adds the VideoRecorder plugin)
                gui_cmd += ['--gui-config', os.environ['IGVC_SIM_GUI_CONFIG']]
            self._spawn(gui_cmd, 'gui')
            self.env = env
        if self.stack:
            for pkg, exe in [q for q in STACK if q[1] not in self.skip] + self.extra_nodes:
                self._spawn(['ros2', 'run', pkg, exe, '--ros-args', '-p', 'use_sim_time:=true'] + (['-p', 'movers_enabled:=' + os.environ.get('IGVC_MOVERS_ENABLED', 'false')] if exe in ('dynamic_obstacle_node', 'local_planner_node', 'task_state_machine_node') else []) + sum([['-p', q] for q in (DOWN_NODE_PARAMS.get(exe, []) if down_camera_on() else []) + self.node_params.get(exe, [])], []), exe)
        self.gt = GroundTruth()
        t0 = time.time()
        while time.time() - t0 < timeout:
            if self.gt.get('igvc_rover'):
                return True
            time.sleep(0.5)
        raise RuntimeError('simulation did not come up: no ground-truth pose for igvc_rover')

    def stop(self):
        victims = []
        for p in self.procs:
            try:
                victims += [p] and [psutil.Process(p.pid)] + psutil.Process(p.pid).children(recursive=True)
            except psutil.NoSuchProcess:
                pass
        for v in victims:
            try: v.send_signal(signal.SIGINT)
            except psutil.NoSuchProcess: pass
        for q in psutil.process_iter():        # detached descendants (e.g. gz sim) carry our private tag in their environment
            try:
                if q.environ().get('IGVC_ROBUST_TAG') == TAG and q.pid != os.getpid() and q not in victims:
                    victims.append(q)
            except (psutil.NoSuchProcess, psutil.AccessDenied):
                pass
        for v in victims:
            try: v.send_signal(signal.SIGINT)
            except psutil.NoSuchProcess: pass
        _, alive = psutil.wait_procs(victims, timeout=6)
        for v in alive:
            try: v.terminate()
            except psutil.NoSuchProcess: pass
        _, alive = psutil.wait_procs(alive, timeout=4)
        for v in alive:
            try: v.kill()
            except psutil.NoSuchProcess: pass
        self.procs = []

    def __enter__(self): self.start(); return self
    def __exit__(self, *a): self.stop()


def write_result(path, data):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w') as f:
        json.dump(data, f, indent=2)
