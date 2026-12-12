#!/usr/bin/env zsh
# Start the simulator on the REAL hall map (maps_20261210, despeckled), car placed on the first point of a line.
# SIMULATION ONLY. Usage (from the repo, after `uj`):
#   LINE=tools/ai_racing_line/results/ga_line_B_cap_1p5.csv zsh scripts/run_sim_real_hall.zsh
set -e
HERE="${0:A:h}"
REPO="${HERE:h}"
source "$HERE/sim_env.zsh"

LINE="${LINE:-$REPO/tools/ai_racing_line/results/ga_line_B_cap_1p5.csv}"
BASE_CFG="$(ros2 pkg prefix f1tenth_gym_ros)/share/f1tenth_gym_ros/config/sim.yaml"
python3 "$REPO/tools/ai_racing_line/gym/make_gym_map.py" --line "$LINE" --base-cfg "$BASE_CFG" \
  --out-dir "$REPO/maps/generated"
exec ros2 launch f1tenth_gym_ros gym_bridge_launch.py config:="$REPO/maps/generated/sim_real_hall.yaml" "$@"
