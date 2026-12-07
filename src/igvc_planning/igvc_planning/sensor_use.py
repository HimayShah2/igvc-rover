"""Per-run sensor-use counters for the local planner. Pure Python, no ROS.

The owner wants proof that each sensor helps. Counters are in planner CYCLES (one plan_step with a goal), except the frame counters.

us_veto       cycles where an ultrasonic point cut a candidate arc that the LiDAR memory alone left open
us_changed    cycles where the chosen arc differs from the arc chosen without the ultrasonic points (a re-plan, run only on us_veto cycles)
tape_veto     cycles where the tape map cut a candidate arc that the obstacle points alone left open
lidar_veto    cycles where the LiDAR memory cut a candidate arc
narrow_*      cycles inside a narrow zone by the state of the measured centring: measured / held (last measurement kept) / map (fallback)
lane_cue      cycles where the camera lane cue was used
tape_frames   /lane_tape_points messages recorded into the tape map; tape_skipped_tilt: dropped by the tilt gate
lane_frames   lane cue messages received
"""
NAMES = ('cycles', 'us_veto', 'us_changed', 'tape_veto', 'lidar_veto', 'narrow_measured', 'narrow_held', 'narrow_map', 'lane_cue',
         'tape_frames', 'tape_skipped_tilt', 'lane_frames')


def arc_cut_source(min_clr_lidar, min_clr_us, min_clr_tape, margin, tape_margin):
    """Which source cut an arc? Arguments are the smallest clearance of the arc to that source (use 9.0 when the source is absent).
    Returns the set of sources whose points alone are inside their margin. 'us' counts as an ultrasonic VETO only when the LiDAR
    memory alone does not cut the arc (otherwise the arc was cut anyway)."""
    cut = set()
    if min_clr_lidar < margin:
        cut.add('lidar')
    if min_clr_us < margin and 'lidar' not in cut:
        cut.add('us')
    if min_clr_tape < tape_margin:
        cut.add('tape')
    if cut & {'lidar', 'us'}:
        cut.discard('tape')          # a tape veto counts only when the arc was open to the obstacle points
    return cut


class SensorUse:
    def __init__(self):
        self.c = {n: 0 for n in NAMES}
        self.last_t = None

    def add(self, name, n=1):
        self.c[name] = self.c.get(name, 0) + n

    def commit_cycle(self, cut, changed=False):
        """cut = set of sources that cut at least one candidate arc this cycle."""
        self.c['cycles'] += 1
        for k in ('us', 'tape', 'lidar'):
            if k in cut:
                self.c[k + '_veto'] += 1
        if changed:
            self.c['us_changed'] += 1

    def narrow(self, state):
        if state in ('measured', 'held', 'map'):
            self.c['narrow_' + state] += 1

    def summary(self, prefix='sensor use'):
        c = self.c
        n = max(1, c['cycles'])
        narrow = c['narrow_measured'] + c['narrow_held'] + c['narrow_map']
        return (f"{prefix}: cycles={c['cycles']} us_veto={c['us_veto']} us_changed_arc={c['us_changed']} tape_veto={c['tape_veto']} "
                f"lidar_veto={c['lidar_veto']} narrow_measured={c['narrow_measured']} narrow_held={c['narrow_held']} narrow_map_fallback={c['narrow_map']} "
                f"(narrow cycles {narrow}) lane_cue={c['lane_cue']} ({100.0 * c['lane_cue'] / n:.0f}% of cycles) "
                f"tape_frames={c['tape_frames']} tape_skipped_tilt={c['tape_skipped_tilt']} lane_frames={c['lane_frames']}")
