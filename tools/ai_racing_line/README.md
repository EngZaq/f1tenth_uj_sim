# GA racing line (AI course project, Zaid + Moatasem)

Minimum-lap-time racing line and speed profile for the F1TENTH UJ car, found by a **genetic algorithm**, compared
with the **TUM minimum-curvature line** (the standard F1TENTH method) and the team's driven lap, on the real hall
map of 10 Dec. Offline, NumPy / SciPy only, no ROS (the `gym/` folder is the ROS part). Built on `behavior/ahmad`;
nothing in Ahmad's or the car's code is changed.

```
pip install trajectory-planning-helpers quadprog   # TUM baseline (quadprog 0.1.14 works with python 3.13)
python3 line.py                 # self-test: speed profile == the car's pure_pursuit_driver rule
python3 run_all.py --quick      # smoke test (~1 min)
python3 run_all.py              # full: 5 scenarios x (3 seeded + 3 random) GA runs x 600 generations (~15 min, 2 cores)
python3 closed_loop_check.py results/ga_line_C_3mps_lat1p5.csv --v-max 3 --a-lat 1.5 --a-accel 1.5 --a-brake 1.5 --comp-delay 0.25
```

## Inputs
- Map + driven lap: `reference/real_car/maps_20261210/` (Moatasem's `maps_20261210/final`: `map_clean.yaml/.pgm`,
  `path_20261210.csv` = race_path.py output of run `20261210_151120`, push method).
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
| Steering delay | 0.26 s (drive → yaw, PP run 155250) | Moatasem commit `da2c55a`, 11 Dec |

## Method
- **Track** (`track.py`): the driven lap resampled every 0.05 m; at each point the allowed sideways offset [lo, hi]
  keeps ≥ 0.45 m from walls and ≤ 0.6 m from the driven lap. `track_from_xy(..., anchor=)` rebuilds the same corridor
  around any other reference line (the rule stays "≤ 0.6 m from the DRIVEN lap").
- **Speed / lap time** (`line.py`): the **same rule as the car's Pure Pursuit** (`speed_profile`): v = min(v_max,
  √(a_lat/|κ|)), forward accel + backward brake passes; self-test = identical to the car's function on 15 cases.
  `score_polyline` judges ANY line on the re-sampled points (clearance, distance to the driven lap, steering limit):
  every number in the results table comes from it, so all lines are judged the same way.
- **TUM baseline** (`tum_baseline.py`): TUM's own `trajectory_planning_helpers.opt_min_curv` QP (Heilmeier et al.
  2019), 0.1 m spacing, one curvature bound (the tighter right side, 1.065 1/m), re-linearised on its own solution
  (damped 0.5) until it stops moving (12 iterations). One line for every scenario (min curvature ignores speed).
- **GA** (`ga.py`): 24 genes in [0, 1] (one control point per ~0.9 m; a periodic spline through them = a smooth closed
  line), on the corridor re-referenced on the TUM line. Fitness = lap time + 0.05 × ∫(dκ/ds)² ds (smoothness);
  constraints by Deb's rule (any line outside the corridor or over 97 % of the 85 % steering limit ranks below every
  feasible line). Tournament (k 3), SBX crossover (η 15, p 0.9), point + "bump" mutation (moves a stretch of the line),
  step 0.15 → 0.01, elitism 2, population 100, 600 generations. Two variants: **seeded** (one individual = the TUM
  line) and **random** (no individual is the TUM line; it is only the coordinate frame).

## Results 12 Dec v2 (map 10 Dec, 23.4 m loop; planned laps, PP speed rule; `results/summary.json`)

| Scenario | Driven lap* | TUM min curvature | **GA best** | GA vs TUM | GA seeded / random (3 seeds each) |
|---|---|---|---|---|---|
| A: v_max 1.0, a_lat 1.5 | 23.36 | 21.95 | **20.56** | −6.3 % | 20.57–20.58 / 20.56–20.59 |
| B: v_max 1.5, a_lat 1.5 | 16.15 | 14.70 | **14.20** | −3.4 % | 14.20–14.21 / 14.20–14.21 |
| C: v_max 3.0, a_lat 1.5 | 11.42 | 9.86 | **9.44** | −4.3 % | 9.44–9.55 / 9.55–9.63 |
| D: v_max 3.0, a_lat 3.0 | 9.17 | 8.02 | **7.94** | −0.9 % | 7.95–7.96 / 7.94–7.97 |
| E: v_max 3.0, a_lat 5.0 | 8.33 | 7.44 | **7.28** | −2.2 % | 7.29–7.30 / 7.28–7.30 |

\* The driven lap needs 138 % of the team's 85 % steering limit: infeasible under the team's own rule. All 30 GA
runs are feasible; GA lines use 95–97 % of the steering limit (TUM ≤ 90 %) and have a little more curvature change
(∫(dκ/ds)² 1.4–2.4 vs TUM 0.7; the v1 GA without smoothness was > 200).

Why the GA wins: minimum curvature is not minimum time. With little grip or a low speed cap (A, B) the fastest line
is the SHORT one (the GA hugs the inside; TUM swings wide); with more speed in the corners (C) the GA takes a wide
line like TUM but places the apexes for lap time. The GA finds the right compromise per car limit; the TUM line is
the same for every car.

## Closed-loop check (`closed_loop_check.py`, `results/closed_loop_check.json`)
Our own copy of the PP control law + kinematic car with the measured 0.26 s steering delay, 3 laps:
- ≤ 1.5 m/s: every line is followed; max XTE GA 0.05 m, TUM 0.05 m, driven lap 0.20 m (it is over the steering
  limit). Flying lap GA 14.25 s vs TUM 14.75 s (B).
- 3 m/s with the PP default (`steer_delay_s` 0): XTE 0.33–0.94 m; the car's 0.4 m / 35° stop rules fire in D and E
  **for every line**. With `steer_delay_s 0.25`: every line followed, XTE ≤ 0.24 m; flying laps GA / TUM:
  C 9.35 / 9.88 s, D 8.15 / 8.15 s, E 7.60 / 7.73 s. → above 1.5 m/s the car needs `steer_delay_s 0.25`.
- The kinematic model has NO grip limit (it cannot slide), so it says nothing about whether a_lat 3–5 is real.

## Outputs (`results/`)
- `ga_line_<scenario>.csv`, `tum_mincurv_line_<scenario>.csv` — team race-path format
  (`x,y,yaw,s,curvature,wall_left_m,wall_right_m`), 0.05 m, drop-in for `pure_pursuit_driver.py path_csv:=`.
- `*_speed.csv` — `planned_speed_mps` per point (`global_path_node speed_file:=`).
- `summary.json`, `closed_loop_check.json`, `lines_on_map.png`, `speed_and_convergence.png`.

## Gym (`gym/`, plan with pass criteria: `gym/GYM_PLAN.md`)
`scripts/run_sim_real_hall.zsh` (Gym on the real hall map, car on the line start), `gym/lap_logger.py` (laps, XTE,
clearance), `gym/pp_sim_fast.py` (the car's PP file unchanged, ceiling raised in memory for 3 m/s, sim only).

## v1 → v2 (12 Dec, same day)
v1 compared the GA with my own L-BFGS "shortest" / "min curvature" lines and claimed 5–10 %. With the real TUM QP
the v1 GA LOST (TUM 9.86 s vs GA 10.73 s in C) and its lines failed the steering limit once re-sampled (curvature
ripple; the normals of the driven lap fan in at the R ≈ 0.8 m corners). v2: TUM baseline, GA on the TUM-referenced
corridor, smoothness term, one scoring function for all lines.

## Gym technical track (12 Dec, `results_gym_technical/`)
`python3 run_all.py --map ../../maps/uj_technical_loop_v1.yaml --path ../../maps/uj_technical_loop_v1_centerline.csv --max-dev 1.0 --controls 36 --out results_gym_technical`
35.3 m, track ~1.47 m wide, corridor 0.21–0.64 m after the 0.45 m clearance ("driven lap" in the plots = the
centerline here). GA vs TUM: A 33.54 / 33.71 s, B 22.37 / 22.47, C 14.94 / 15.06, D 11.67 / 11.80, E 11.19 / 11.24
(gain 0.4–1.1 %, all 30 runs feasible). Narrow corridor = little room for line choice.
Closed loop (`results_gym_technical/closed_loop_check.json`): 3 m/s without delay compensation -> XTE stop for both
lines in C–E; with steer_delay_s 0.25 -> wall clearance 0.15–0.18 m (D), 0.01–0.03 m and XTE stop (E).
Research plan built on these results: Claude Docs "Research plan: delay-aware GA racing line for F1TENTH UJ".

## Delay-aware GA (13 Dec, `dga.py`, `results_dga/`) — research plan E3
Fitness = closed-loop flying lap of our PP copy driving the line on a kinematic car with the measured 0.26 s
delay (`cl_sim.c`, C port of closed_loop_check, identical results); constraints add closed-loop XTE <= 0.30 m and
clearance >= 0.25 m. 3 seeded + 3 random runs, pop 60, 200 generations (still improving at 200: more helps).
3 m/s (scenario C), PP params v_max 3, a_lat 1.5, accel 1.5, brake 1.5; closed-loop lap / max XTE:

| Track, PP compensation | TUM | GA open loop | **Delay-aware GA** |
|---|---|---|---|
| technical, none (car default) | 15.90 s, XTE 0.41 -> **PP stops** | 16.08 s, XTE 0.48 -> **PP stops** | **15.68 s, XTE 0.29, drivable** |
| technical, steer_delay_s 0.25 | 15.25 s, 0.18 | 15.08 s, 0.18 | 15.13 s, 0.19 |
| hall, none | 10.05 s, XTE 0.33 (over 0.30) | 9.73 s, XTE 0.39 (over 0.30) | **9.90 s, XTE 0.24, drivable** |
| hall, steer_delay_s 0.25 | 9.88 s, 0.06 | 9.35 s, 0.07 | 9.38 s, 0.06 |

Reading: without delay compensation only the delay-aware line is drivable at 3 m/s (H3 supported); with Moatasem's
compensation the open-loop GA line is already as good (the delay-aware fitness adds nothing there).
Exported lines: `results_dga/dga_line_<track>_C_delay26_comp<00|25>.csv` (team format), driven by the Gym suite.

## One-command Gym suite (13 Dec) — see RUN_TOMORROW.md
`gym/run_gym_suite.py` (15 runs, auto-stop, results table), `gym/compare_runs.py`, `tests/test_gym_tools.py`
(offline tests with a fake rclpy: logger laps / stall / collisions, relay delay, compare, suite CLI).

## Race-car GA, friction ellipse (14 Dec, `formula_line.py`, `results_formula/`) — plain explanation: HOW_IT_WORKS.md
Goal: the car should take corners like a race car (brake straight, carry speed through the apex, accelerate out).
`line.py` gained `Limits(gg=True)`: one grip budget shared by cornering and braking/accelerating
((a_x/a_long)^2 + (a_y/a_lat)^2 <= 1, Velenis & Tsiotras 2008; Kapania et al. 2016; Heilmeier et al. 2019).
The PP rule lets the car brake fully *and* corner at the limit at once, which a tyre cannot do.
`formula_line.py` runs the GA with that model and, with the same budget, the GA with the PP rule, then judges all
lines with the race-car model. Hall map, 1500 gens x 100, 3 seeded + 3 random runs each, all 36 feasible,
runs agree within 0.03 s (600 gens gave the same numbers: converged).

| scenario (v_max 3) | TUM | GA (PP rule) | race-car GA | vs TUM |
|---|---|---|---|---|
| C a_lat 1.5 | 10.352 | 10.085 | **10.074** | -2.7 % |
| D a_lat 3   | 8.336  | 8.360  | **8.310**  | -0.3 % |
| E a_lat 5   | 7.554  | 7.469  | **7.429**  | -1.6 % |

The GA tuned on the PP rule loses to TUM in D under shared grip: the wrong car model gives a worse line.
Race-car line in D: out-in-out in both hairpins, hairpin minimum 2.04 m/s (TUM 1.92, GA-PP 1.71); see
`formula_*.png` (red brake / green accelerate) and `speed_*.png`.
Closed loop (`closed_loop_formula.py`, `results_formula/closed_loop.txt`, 0.26 s delay, 4 laps): C without
compensation all clean (TUM 10.10 s XTE 0.31; race-car line + PP speeds 9.80 s XTE 0.23; + race-car speeds 10.15 s
XTE 0.18). With steer_delay_s 0.25 all clean in C, D, E. The kinematic model cannot slide, so it cannot reward
staying inside the grip budget.
Race-car speeds reach PP only in simulation: `gym/pp_sim_fast.py --speed-csv`. Gym set: `run_gym_suite.py --only 'F-*'`
(8 runs, predictions written before running, not run yet). Open: measure a_lat on the car (circle test).

Technical track (Gym map `uj_technical_loop_v1`, 8 corners, 600 gens x 100, 36 control points, corridor 1.0 m,
`results_formula_technical/`, all 36 runs feasible, seeded and random starts within 0.06 s):

| scenario (v_max 3) | TUM | GA (PP rule) | race-car GA | vs TUM |
|---|---|---|---|---|
| C a_lat 1.5 | 15.933 | 16.033 | **15.922** | -0.1 % |
| D a_lat 3   | 12.130 | 12.010 | **11.943** | -1.5 % |
| E a_lat 5   | 11.235 | **11.191** | 11.194 | -0.4 % |

Closed loop there (3 laps, 0.26 s delay): in C without compensation the race-car line with its own speeds is clean
with the lowest tracking error (0.32 m; TUM 0.39 m), while the GA tuned on the PP rule trips the 0.4 m stop rule.
D is clean for every line only with steer_delay_s 0.25; E at 3 m/s is not clean for any line, TUM included
(the delay, not the line, is the limit there).

## Open
- Gym runs (G1 plan). Real a_lat (circle test at rising speed): until then C–E are "what if".
- Track changes every race: time to a line on a new map = TUM ~5 s + GA ~60 s per seed (2 cores).
