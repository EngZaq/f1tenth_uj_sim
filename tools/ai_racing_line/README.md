# GA racing line (AI course project, Zaid + Moatasem)

Minimum-lap-time racing line and speed profile for the F1TENTH UJ car, found by a **genetic algorithm**, compared
with the classical lines (shortest path, minimum curvature) and the team's driven lap. Offline, NumPy / SciPy only,
no ROS. Built on `behavior/ahmad`; nothing in Ahmad's code is changed.

```
python3 line.py                 # self-test: speed profile == the car's pure_pursuit_driver rule
python3 run_all.py --quick      # smoke test (1 seed, 100 generations, ~1 min)
python3 run_all.py              # full: 5 scenarios x 3 seeds x 800 generations (~10 min on 2 cores)
```

## Inputs
- Map + driven lap: `reference/real_car/maps_20261210/` (copied from Moatasem's `maps_20261210/final`:
  `map_clean.yaml/.pgm`, `path_20261210.csv` = race_path.py output of run `20261210_151120`, push method).
- Car limits (from `f1tenth_uj` branch `moatasem/real-car-tests`, 11 Dec):

| Limit | Value | Source |
|---|---|---|
| Wheelbase | 0.26 m | `vehicle_params.yaml` (CONFIRMED) |
| Steering | left 0.349 / right 0.315 rad, used at 85 % → max curvature 1.190 / 1.065 1/m | `session.sh` AUTO launch; race_path `steer_margin` 0.85 |
| Wall clearance | ≥ 0.45 m from any occupied cell (specks ≤ 8 cells ignored) | race_path `--clear-m` |
| Max move from the driven lap | 0.6 m | race_path `--max-move-m` (map has open sides) |
| Cornering grip a_lat | 1.5 m/s² (PP default) — **NOT measured**; scenarios D/E use 3 and 5 | `pure_pursuit_driver.py` |
| Acceleration | 0.5 m/s² (PP default) for A/B; 1.5 assumed for C–E (VESC ramp allows ~3.0) | PP default; VESC Tool 23 Nov |
| Braking | 1.0 (PP default) / 5 A fit 0.43 + 0.73 v / 15 A fit 0.89 + 0.68 v m/s² | `SESSION_RESULTS_2026-12-06.md` §6 (stops up to 1.88 m/s) |

## Method
- **Track** (`track.py`): the driven lap is resampled every 0.05 m; at each point the allowed sideways offset
  [lo, hi] is the stretch of the normal that keeps ≥ 0.45 m from walls and ≤ 0.6 m from the lap.
- **Chromosome** (`ga.py`): 24 genes in [0, 1], one per control point (~1 m apart); a periodic cubic spline through
  them gives a smooth closed line.
- **Fitness** (`line.py`): lap time from the **same speed rule as the car's Pure Pursuit** (`speed_profile`:
  v = min(v_max, √(a_lat/|κ|)), forward accel + backward brake passes) — so the lap time is what PP would plan on
  that line. Constraints with Deb's rule: any line outside the corridor or over 85 % of the steering lock ranks
  below every feasible line.
- **Operators**: tournament (k = 3), SBX crossover (η 15, p 0.9), point + "bump" mutation (moves a stretch of the
  line), step decaying 0.15 → 0.01, elitism 2, population 100. The driven lap is one initial individual.
- **Baselines** on the same 24-gene representation (L-BFGS-B from the driven lap): shortest path, minimum curvature
  (the classical F1TENTH line). The driven lap itself is reported too (it needs > 85 % of the right lock: infeasible
  under the team's own rule; the 11 Dec `--method fit` line fixes that but is not in the map folder).

## Outputs (`results/`)
- `summary.json` — every scenario: lap, length, mean / peak speed, steering use, GA seeds, gain vs min curvature.
- `ga_line_<scenario>.csv` — team race-path format (`x,y,yaw,s,curvature,wall_left_m,wall_right_m`), 0.05 m,
  drop-in for `pure_pursuit_driver.py path_csv:=` and `global_path_node path_file:=`.
- `ga_line_<scenario>_speed.csv` — `planned_speed_mps` per point (`global_path_node speed_file:=`).
- `mincurv_line_<scenario>.csv` (+ speed) — the classical baseline, same format.
- `lines_on_map.png`, `speed_and_convergence.png`.

## Results 12 Dec (map 10 Dec, 23.4 m loop; lap times from the PP speed rule; 3 GA seeds × 800 generations)

| Scenario | Driven lap* | Shortest | Min curvature | **GA best** (seeds) | GA vs min curv. | GA mean / peak speed |
|---|---|---|---|---|---|---|
| A: v_max 1.0, a_lat 1.5 | 23.36 | 23.17 | 24.71 | **22.17** (22.17–22.21) | −10.3 % | 1.00 / 1.00 |
| B: v_max 1.5, a_lat 1.5 | 16.14 | 16.23 | 16.61 | **15.41** (15.41–15.42) | −7.2 % | 1.45 / 1.50 |
| C: v_max 3.0, a_lat 1.5 | 11.42 | 13.90 | 11.76 | **10.73** (10.73–10.82) | −8.7 % | 2.11 / 3.00 |
| D: v_max 3.0, a_lat 3.0 | 9.16 | 10.36 | 9.31 | **8.84** (8.84–8.90) | −5.1 % | 2.58 / 3.00 |
| E: v_max 3.0, a_lat 5.0 | 8.33 | 8.64 | 8.42 | **7.98** (7.98–7.98) | −5.3 % | 2.81 / 3.00 |

\* The driven lap is **infeasible** under the team's own rule (needs 138 % of the 85 % steering limit); every other
line is feasible (corridor + steering), min wall clearance of the exported GA lines 0.52–0.72 m.

Caveats (read before quoting the numbers):
- The shortest / min-curvature baselines are a first version (L-BFGS-B on the same 24 genes, penalties); in A the
  GA line is shorter than the "shortest path" result, so that baseline got stuck. Next: a proper QP min-curvature
  (TUM `global_racetrajectory_optimization`) so the comparison cannot be argued with.
- The GA line rides at ~100 % of the (85 %) steering limit and has small curvature ripple in the corners (jagged
  speed trace): add a curvature-rate term before the car.
- a_lat and accel 1.5 are assumptions (see the limits table); only A/B use measured / default car values.

## Not done yet / next
- Gym check: drive `ga_line_*.csv` with the car's `pure_pursuit_driver.py` (as Ahmad's S9 ran the behaviour node).
- Real a_lat: a circle test at rising speed; until then C–E are "what if" numbers.
- The 11 Dec map / `--method fit` line, if Moatasem builds one.
