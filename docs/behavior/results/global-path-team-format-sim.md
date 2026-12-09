Report: Ch. 4 · Req: F4, S5

# Planner on a global path in the team's format, Gym with 3 boxes (S5), 9 Dec 2026

Setup: `scripts/run_sim_boxes.zsh` (3 boxes, side 0.25 m), `obstacle_detector_node` (sim YAML), `local_planner_node` (sim YAML: 0.4189 rad, wheelbase 0.33, 1.0 / 0.6 m/s) with `path_file:=reference/generated/sim_race_path.csv`. That path was made by the **team's own** `race_path.build_path` (car repo `742792c`) from our sim lap, written in the team's format (`x,y,yaw,s,curvature`): 699 points, 34.94 m, feasible, ≥ 0.483 m from walls (`tools/behavior/make_team_format_path.py`). Ahmad's laptop, no bag recorded.
Pass criteria (set before): ≥ 1 lap, AVOID at each box and back to FOLLOW, no STOP, no contact.

| Metric | Value |
|---|---|
| path loaded | `sim_race_path.csv, 34.94 m` |
| laps | 1 full lap (s 0.74 → 34.59 → 0.67) + start of lap 2 (Ctrl-C) |
| box 1 (s ≈ 3.6–7.5) | AVOID offset −0.15, reached d = −0.22, back to FOLLOW |
| box 2 (s ≈ 13.6–16.1) | AVOID offset +0.15 → +0.30, back to FOLLOW |
| box 3 (s ≈ 20.8–26.4) | AVOID offset −0.15 → −0.30, reached d = −0.28, back to FOLLOW |
| stops | none (speed 1.0 FOLLOW / 0.6 AVOID throughout) |
| steering | −0.171 … +0.164 rad (limit 0.4189) |
| contact | none (Ahmad, by eye in Foxglove) |
| detector | 0.5–0.7 ms per scan, 0–1 box seen |

Offline, same path (`lp_offline_run.py`, 4 starts): 4/4 laps, 0 contacts, min clearance 0.151–0.160 m (hand route: 0.065 m); at car limits (0.315 rad, wheelbase 0.26, 0.7 / 0.5 m/s): 4/4, 0 contacts, ≥ 0.150 m.

Result: ✔ all 4 criteria. On Ctrl-C the planner published its stop, then rclpy raised `RuntimeError: Unable to convert call argument` while taking a message during shutdown (harmless, known rclpy behaviour).
Sim-vs-car gap: perfect Gym pose (no AMCL yet, S9), Gym brakes, sim limits; the car path will be the team's `path_<date>.csv` from a real recorded lap.
