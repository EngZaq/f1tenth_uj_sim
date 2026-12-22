# 22 Dec map: GA lines closer to the walls, for the 26 Dec runs

Made 22 Dec night. Same GA v2 as `results_car22dec_ga2/` (TUM seed, 400 generations, 2 seeds, 48 genes, k_margin 0.99,
pinned at the tape), only the corridor changes:

    python3 run_ga2.py --map maps_20261222/final/clean/map_clean.yaml --path maps_20261222/final/path/path_20261222.csv \
        --out <dir> --gens 400 --seeds 2 --controls 48 --clear <0.40|0.35> --max-dev <0.6|1.2> --lat 2.0,2.5 \
        --k-margin 0.99 --pin-start 0,0,1.2,0.05

`--clear` = minimum distance from the line to a wall; `--max-dev` = how far the line may leave the driven lap
(team rule today 0.6 m; 1.2 m needs Moatasem's OK). The car line is `ga2_line_lat2.0.csv` of each folder.

## line_check.py (race_path's rules)

| line | length | worst point (rule <= 85 % of lock) | wall clearance | planned lap a_lat 1.5 / 2.0 / 2.5 |
|---|---|---|---|---|
| 22 Dec GA line (car today) | 37.17 m | 83.4 % | 0.452 m | 19.10 / 17.21 / 16.01 s |
| c0.40_d0.6 | 36.48 m | 76.5 % | 0.405 m | 18.04 / 16.33 / 15.24 s |
| c0.35_d0.6 | 36.24 m | 78.6 % | 0.354 m | 17.47 / 15.87 / 14.83 s |
| c0.40_d1.2 | 36.08 m | 76.3 % | 0.405 m | 17.66 / 16.09 / 15.05 s |
| c0.35_d1.2 | 35.75 m | 77.3 % | 0.354 m | 16.96 / 15.49 / 14.52 s |

All pass (0.35 m lines sit at the flag limit). Every line passes the tape 0.06-0.07 m from it. GA vs TUM: equal at
0.40 m; at 0.35 m the GA is 0.22-0.26 % faster (a_lat 2.0).

## Simulator predictions (pure_pursuit_driver.simulate, 3 noise seeds)

Car model from the 22 Dec bags: steering delay 0.18 s + lag 0.12 s, the car turns 1.055 x the command to the left and
1.24 x to the right. GA-5 settings (3.0 m/s profile, accel 1.5, lookahead 0.8 / 2.2). "car" = sim x the GA-5
car / sim ratios (lap x 1.033, max XTE x 1.27). Body-to-wall = distance from the car body, driven on the line, to the
nearest wall, minus the expected car max XTE (the guard keeps 0.08 m).

MPC with `mpc_steer_gain 1.055`, `mpc_steer_gain_right 1.24`:

| line | a_lat 2.0: lap / max / body-to-wall | a_lat 2.25 | a_lat 2.5 |
|---|---|---|---|
| 22 Dec GA line | 17.6 s / 0.16 m / 0.17 m | 16.9 s / 0.16 / 0.17 | 16.4 s / 0.20 / 0.13 |
| c0.40_d0.6 | 16.6 s / 0.14 / 0.17 | 16.0 s / 0.15 / 0.16 | 15.5 s / 0.15 / 0.15 |
| c0.35_d0.6 | 16.1 s / 0.13 / 0.13 | 15.6 s / 0.13 / 0.12 | 15.1 s / 0.15 / 0.11 |
| c0.40_d1.2 | 16.4 s / 0.12 / 0.18 | 15.8 s / 0.15 / 0.15 | 15.3 s / 0.14 / 0.17 |
| c0.35_d1.2 | 15.8 s / 0.12 / 0.13 | 15.2 s / 0.13 / 0.12 | 14.8 s / 0.16 / 0.09 |

Today's MPC (no gain), body-to-wall at a_lat 2.5: 22 Dec line -0.01, c0.40_d0.6 0.02, c0.35_d0.6 -0.03,
c0.40_d1.2 0.03, c0.35_d1.2 -0.06 m. **The closer lines are only for the MPC with the steering gains, after the
23 Dec runs confirm its error.**

## The guard (23 Dec, guard_path_source plan)

physical_path_guard.plan_trajectory sweeps the car's OWN pose first (0, 0, 0 in base_link), then the line ahead,
with the body + 0.08 m. So the guard stops the car when the body-to-wall above drops below 0.08 m (plus LiDAR
noise and the ducts moving: count ~0.10 m). With the gain MPC at a_lat 2.5 the expected body-to-wall is:
22 Dec line 0.13, c0.40_d0.6 0.15, c0.40_d1.2 0.17 (clear of the guard), c0.35_d0.6 0.11, c0.35_d1.2 0.09 m
(guard stops likely). The 0.35 m lines are for a car max XTE E <= 0.10 m only.

## Which line on 26 Dec (measured max XTE E of the gain MPC on 23 Dec at the a_lat to be used)

- E <= 0.16 m, 0 guard stops and judge plan >= 98 % in G3-G5, corridor 1.2 agreed: c0.40_d1.2 (~15.3 s at 2.5).
- Same, corridor 0.6: c0.40_d0.6 (~15.5 s at 2.5).
- E <= 0.10 m: a 0.35 m line becomes possible (body-to-wall >= 0.15 m).
- E 0.16-0.20 m: the c0.40 lines at a_lat 2.0-2.25 only.
- E > 0.20 m or the gains not confirmed: stay on the 22 Dec line.
- First laps on a new line at 1.0-2.0 m/s (G3-G5 run on the 22 Dec line, so they do not test the guard 0.40 m
  from a wall).

Limits: one day of bags for the steering model; no tyre grip in the simulator (the car reached 3.2 m/s^2 sideways on
22 Dec without slipping; a_lat 2.5 goes past that); the car / sim ratios come from the MPC without the gain.
