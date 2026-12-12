#!/usr/bin/env zsh
# Kept for GYM_PLAN.md: same as  TRACK=hall zsh scripts/run_sim_line.zsh
HERE="${0:A:h}"
TRACK=hall LINE="${LINE:-${HERE:h}/tools/ai_racing_line/results/ga_line_B_cap_1p5.csv}" exec zsh "$HERE/run_sim_line.zsh" "$@"
