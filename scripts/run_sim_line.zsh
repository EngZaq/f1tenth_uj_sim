#!/usr/bin/env zsh
# Start the simulator on a map with the car placed on the first point of a racing line (SIMULATION ONLY).
# Usage (from the repo, after `uj`):
#   TRACK=hall      LINE=tools/ai_racing_line/results/ga_line_B_cap_1p5.csv zsh scripts/run_sim_line.zsh
#   TRACK=technical LINE=tools/ai_racing_line/results_gym_technical/ga_line_B_cap_1p5.csv zsh scripts/run_sim_line.zsh
# hall = reference/real_car/maps_20261210 (despeckled); technical = maps/uj_technical_loop_v1 (the team Gym track).
set -e
HERE="${0:A:h}"
REPO="${HERE:h}"
source "$HERE/sim_env.zsh"

TRACK="${TRACK:-hall}"
case "$TRACK" in
  hall)      MAP="$REPO/reference/real_car/maps_20261210/map_clean.yaml"; NAME=real_hall_20261210 ;;
  technical) MAP="$REPO/maps/uj_technical_loop_v1.yaml"; NAME=technical_loop_v1_line ;;
  *) echo "TRACK must be hall or technical" >&2; exit 2 ;;
esac
LINE="${LINE:?set LINE=<line csv>}"
BASE_CFG="$(ros2 pkg prefix f1tenth_gym_ros)/share/f1tenth_gym_ros/config/sim.yaml"
python3 "$REPO/tools/ai_racing_line/gym/make_gym_map.py" --map "$MAP" --name "$NAME" --line "$LINE" \
  --base-cfg "$BASE_CFG" --out-dir "$REPO/maps/generated"
exec ros2 launch f1tenth_gym_ros gym_bridge_launch.py config:="$REPO/maps/generated/sim_$NAME.yaml" "$@"
