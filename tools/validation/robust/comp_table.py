#!/usr/bin/env python3
"""Table of the competition bench runs: python3 comp_table.py OUT_DIR  (reads every OUT_DIR/*/summary.json written by comp_bench.py)."""
import glob, json, os, sys
d = sys.argv[1] if len(sys.argv) > 1 else '/tmp/claude-1000/comp_bench'
print('| run | verdict | NAV STOP err (m) | PARK err (m) | min clearance (m) | time (s) | max pose err (m) | axis fixes | LiDAR fixes | failed rows |')
print('|---|---|---|---|---|---|---|---|---|---|')
for p in sorted(glob.glob(os.path.join(d, '*', 'summary.json'))):
    s = json.load(open(p))
    print(f"| {os.path.basename(os.path.dirname(p))} | {s.get('verdict')} | {s.get('nav_err')} | {s.get('park_err')} | {s.get('min_clr')} | {s.get('time_s')} | {s.get('pose_err_max')} | "
          f"{len(s.get('fixes', []))} | {len(s.get('lidar_fixes', []))} | {', '.join(s.get('failed', []))} |")
