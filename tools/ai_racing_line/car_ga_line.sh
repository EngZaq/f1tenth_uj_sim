#!/usr/bin/env bash
# car_ga_line.sh (23 Dec): the day's GA race line from the day's map, in one command, for the car.
#
# The track is rebuilt every morning, so every session needs its own map AND its own GA line: a duct 10 cm off
# moves the wall 10 cm closer to a line that runs 0.40-0.45 m from it.
#
#   bash car_ga_line.sh <map final dir> [clear_m 0.45] [max_dev_m 0.6] [tag ga]
#   e.g. bash car_ga_line.sh ~/f1tenth_hw_evidence/maps_20261223/final               -> maps_20261223_ga/final
#        bash car_ga_line.sh ~/f1tenth_hw_evidence/maps_20261223/final 0.40 1.2 ga040w -> maps_20261223_ga040w/final
#
# In:  <map final dir>/clean/map_clean.yaml and the newest <map final dir>/path/path_*.csv (build_map.sh's centre line;
#      map origin = the start tape).
# Does: run_ga2.py (GA v2, TUM seed, 400 generations, 2 seeds, 48 genes, k_margin 0.99, pinned at the tape, a_lat 2.0;
#      the settings of the 22 Dec car line), then line_check.py from the car repo when it is there.
# Out: <evidence>/maps_<date>_<tag>/final/{clean (copy), path/path_<date>_ga.csv (+ .json, .png)}: the layout of
#      maps_20261222_ga, so session.sh takes it with M=<that dir> (SESSION_LINE=ga picks path_*_ga.csv).
#      Exit 1 when the GA line is infeasible or line_check fails: do not race it.
# About 1-3 min on a laptop (2 processes). Car repo for line_check: $CAR_REPO, else ~/f1tenth_uj_car, else ~/f1tenth_uj.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
[ $# -ge 1 ] || { sed -n '2,20p' "$0"; exit 2; }
MAPF="$(cd "$1" && pwd)"; CLEAR="${2:-0.45}"; DEV="${3:-0.6}"; TAG="${4:-ga}"
YAML="$MAPF/clean/map_clean.yaml"
[ -f "$YAML" ] || { echo "no $YAML"; exit 2; }
CENTRE=$(ls -t "$MAPF"/path/path_*.csv 2>/dev/null | grep -v '_ga\.csv$' | head -1 || true)
[ -n "$CENTRE" ] || { echo "no centre line path_*.csv in $MAPF/path"; exit 2; }
MAPDIR="$(dirname "$MAPF")"; NAME="$(basename "$MAPDIR")"                # maps_20261223
DATE="${NAME#maps_}"; DATE="${DATE%%_*}"                                 # 20261223
OUT="$(dirname "$MAPDIR")/${NAME}_${TAG}/final"
[ "$OUT" != "$MAPF" ] || { echo "output = input folder; give a tag"; exit 2; }
python3 -c "import numpy, scipy, PIL, matplotlib, trajectory_planning_helpers" 2>/dev/null || {
    echo "missing Python packages: pip install --user numpy scipy pillow matplotlib trajectory-planning-helpers"; exit 2; }
WORK="$(mktemp -d)"; trap 'rm -rf "$WORK"' EXIT
echo "[ga] map $YAML"; echo "[ga] centre line $(basename "$CENTRE"); clear $CLEAR m, corridor $DEV m -> $OUT"
PYTHONPATH="$HERE${PYTHONPATH:+:$PYTHONPATH}" python3 "$HERE/run_ga2.py" --map "$YAML" --path "$CENTRE" --out "$WORK" \
    --gens 400 --seeds 2 --controls 48 --clear "$CLEAR" --max-dev "$DEV" --lat 2.0 --k-margin 0.99 \
    --pin-start 0,0,1.2,0.05 | tee "$WORK/run.log"
[ -f "$WORK/ga2_line_lat2.0.csv" ] || { echo "[ga] FAIL: no GA line written"; exit 1; }
mkdir -p "$OUT/path"; rm -rf "$OUT/clean"; cp -r "$MAPF/clean" "$OUT/"
LINE="$OUT/path/path_${DATE}_ga.csv"
cp "$WORK/ga2_line_lat2.0.csv" "$LINE"; cp "$WORK/lines.png" "$OUT/path/path_${DATE}_ga.png"
python3 - "$WORK/summary.json" "$LINE" "$NAME" "$(basename "$CENTRE")" "$CLEAR" "$DEV" > "$OUT/path/path_${DATE}_ga.json" <<'EOF'
import json, sys, math
import numpy as np
summ, line, name, centre, clear, dev = sys.argv[1:7]
s = json.load(open(summ)); sc = s['scenarios']['lat2.0']
a = np.genfromtxt(line, delimiter=',', names=True)
d = np.hypot(a['x'], a['y']); k = int(np.argmin(d))
print(json.dumps(dict(
    method='ga2 (GA v2 seeded from the TUM min-curvature line, lap-time objective at a_lat 2.0, k_margin 0.99, pinned '
           'at the tape; sim repo tools/ai_racing_line/car_ga_line.sh)',
    source_map=name, source_path=centre, corridor=dict(clear_m=float(clear), max_dev_m=float(dev)),
    length_m=round(float(a['s'][-1] + math.hypot(a['x'][0] - a['x'][-1], a['y'][0] - a['y'][-1])), 3), points=len(a),
    ga2=sc['ga2'], tum=sc['tum'], centerline=sc['centerline'],
    start_mark=dict(dist_from_tape_m=round(float(d[k]), 3), line_heading_deg=round(math.degrees(float(a['yaw'][k])), 1))),
    indent=1))
EOF
python3 - "$OUT/path/path_${DATE}_ga.json" <<'EOF'
import json, sys
j = json.load(open(sys.argv[1])); g = j['ga2']; c = j['centerline']; m = j['start_mark']
print('[ga] GA line: %.2f m, feasible %s, %s %% of the 85 %% steering rule, wall clearance %.3f m, planned lap at a_lat 2.0 '
      '%.2f s (centre line %.2f s); tape %.2f m from the line, line heading %.1f deg there' % (
          j['length_m'], g['feasible'], g.get('steer_pct_of_85pct_lock'), g['clearance_min_m'], g['lap_s'], c['lap_s'],
          m['dist_from_tape_m'], m['line_heading_deg']))
ok = g['feasible'] and m['dist_from_tape_m'] <= 0.6 and abs(m['line_heading_deg']) <= 45
sys.exit(0 if ok else 1)
EOF
CAR="${CAR_REPO:-}"; [ -n "$CAR" ] || for c in ~/f1tenth_uj_car ~/f1tenth_uj; do [ -f "$c/tools/real_car_tests/line_check.py" ] && { CAR="$c"; break; }; done
if [ -n "$CAR" ] && [ -f "$CAR/tools/real_car_tests/line_check.py" ]; then
    python3 "$CAR/tools/real_car_tests/line_check.py" "$YAML" "$LINE"
else
    echo "[ga] line_check.py not found (CAR_REPO): the GA's own check above only"
fi
echo "[ga] OK: on the Jetson M=<evidence>/$(basename "$(dirname "$OUT")")/final"
