#!/usr/bin/env python3
"""S1 navigation suite (s1_navigation.py, unchanged) with pose_estimator_node on the encoder-less speed source.

Runs the same cases and pass rules; only the Sim is patched so that pose_estimator_node gets speed_source:=<S1_SPEED_SOURCE>
(default fused) and visual_odometry_node runs as well (the real stack). Results go to $ROBUST_RESULTS/s1_navigation.json
(same file name as the plain suite, so point ROBUST_RESULTS at a separate directory).
Env: S1_SPEED_SOURCE (fused | encoders), S1_POSE_PARAMS (extra pose_estimator_node params, e.g. icr_x:=0.0,pitch_correction:=false), plus everything s1_navigation.py / harness.py read. argv: case-name filters.
"""
import os, sys
sys.path.insert(0, os.path.dirname(__file__))
import harness

SOURCE = os.environ.get('S1_SPEED_SOURCE', 'fused')
_init = harness.Sim.__init__


def _patched_init(self, *a, **kw):
    params = {k: list(v) for k, v in (kw.pop('node_params', None) or {}).items()}
    params.setdefault('pose_estimator_node', []).append(f'speed_source:={SOURCE}')
    params['pose_estimator_node'] += [q for q in os.environ.get('S1_POSE_PARAMS', '').split(',') if q.strip()]
    extra = list(kw.pop('extra_nodes', ()) or ())
    if SOURCE != 'encoders' and ('igvc_perception', 'visual_odometry_node') not in extra:
        extra.append(('igvc_perception', 'visual_odometry_node'))
    _init(self, *a, node_params=params, extra_nodes=extra, **kw)


harness.Sim.__init__ = _patched_init
print(f'S1 with speed_source={SOURCE}', flush=True)
import s1_navigation  # noqa: E402,F401  pylint: disable=unused-import  (runs the suite on import)
