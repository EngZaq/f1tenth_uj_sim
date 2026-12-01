#!/usr/bin/env zsh
# Start the simulator on the team track WITH static boxes (SIMULATION ONLY).
# Usage (from the repo, after `uj`):   zsh scripts/run_sim_boxes.zsh
# Change the boxes with BOXES, e.g.:   BOXES="8,0.35,0.25 20,-0.3,0.3" zsh scripts/run_sim_boxes.zsh
# Each box is  s,d,side  (m along the centerline, m sideways + = left, box side in m).
set -e
HERE="${0:A:h}"
REPO="${HERE:h}"
source "$HERE/sim_env.zsh"

BOXES="${BOXES:-8,0.35,0.25 17,-0.35,0.25 26,0.30,0.25}"
OUT="$REPO/maps/generated/uj_technical_loop_v1_boxes"

box_args=()
for b in ${=BOXES}; do box_args+=(--box "$b"); done
python3 "$REPO/tools/behavior/make_box_map.py" \
  --map "$REPO/maps/uj_technical_loop_v1.yaml" \
  --centerline "$REPO/maps/uj_technical_loop_v1_centerline.csv" \
  "${box_args[@]}" --out "$OUT"

# Copy the simulator's installed config and point it at the boxed map.
# The installed sim.yaml itself is never edited.
BASE_CFG="$(ros2 pkg prefix f1tenth_gym_ros)/share/f1tenth_gym_ros/config/sim.yaml"
CFG="$REPO/maps/generated/sim_boxes.yaml"
python3 - "$BASE_CFG" "$CFG" "$OUT" <<'PY'
import sys, yaml
from pathlib import Path
base, cfg, out = sys.argv[1:]
data = yaml.safe_load(Path(base).read_text())
data['bridge']['ros__parameters']['map_path'] = out
Path(cfg).write_text(yaml.safe_dump(data, sort_keys=False))
PY
echo "Simulator config: $CFG (map: $OUT.yaml)"
exec ros2 launch f1tenth_gym_ros gym_bridge_launch.py config:="$CFG" "$@"
