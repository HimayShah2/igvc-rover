#!/usr/bin/env bash
# Field-test parameter file = the repo rover_params.yaml + a few test overrides. Run it again after every git pull, so the test file
# never falls behind the repo (the hand-made ~/rover_params_obstacle.yaml missed heading_min_w on 2026-12-17).
#   bash ~/igvc-rover/tools/real/make_test_params.sh                       -> ~/rover_params_test.yaml (max_v 0.2, flow off)
#   MAX_V=0.3 bash ~/igvc-rover/tools/real/make_test_params.sh             -> faster
#   FLOW=1 bash ~/igvc-rover/tools/real/make_test_params.sh                -> keep /vo_speed from the MTF-02P on
#   OUT=~/p.yaml EXTRA="wp_stuck_s: 8.0;rev_commit_max_tries: 1" bash .../make_test_params.sh   (extra key: value pairs, ';' separated)
# Use it:  rover_start params_file:=$HOME/rover_params_test.yaml
set -eu
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
OUT="${OUT:-$HOME/rover_params_test.yaml}"
FLOWV=false; [ "${FLOW:-0}" = "1" ] && FLOWV=true
python3 - "$REPO/src/igvc_bringup/config/rover_params.yaml" "$OUT" "max_v: ${MAX_V:-0.2}" "enable_flow_vo: $FLOWV" ${EXTRA:+"$(echo "$EXTRA" | tr ';' '\n')"} <<'PY'
import re, sys
src, out, *pairs = sys.argv[1:]
pairs = [p.strip() for chunk in pairs for p in chunk.split('\n') if p.strip()]
lines = open(src).read().splitlines()
for p in pairs:
    key = p.split(':', 1)[0].strip()
    pat = re.compile(r'^(\s+)' + re.escape(key) + r':')
    hit = [i for i, l in enumerate(lines) if pat.match(l)]
    if len(hit) > 1:
        sys.exit(f'make_test_params: {key} appears {len(hit)} times in {src}: fix the repo file first')
    if hit:
        lines[hit[0]] = pat.match(lines[hit[0]]).group(1) + p + '    # field-test override (make_test_params.sh)'
    else:
        lines.append('    ' + p + '    # field-test override (make_test_params.sh)')
open(out, 'w').write('\n'.join(lines) + '\n')
import yaml
d = yaml.safe_load(open(out))['/**']['ros__parameters']
print(out + ': ' + ', '.join(f"{p.split(':')[0].strip()}={d[p.split(':')[0].strip()]}" for p in pairs))
PY
