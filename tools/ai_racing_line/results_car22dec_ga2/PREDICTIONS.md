# 22 Dec map (maps_20261222): GA v2 line + predictions for the car runs

Car line: `ga2_line_lat2.0.csv` -> on the car `maps_20261222_ga/final/path/path_20261222_ga.csv`.
line_check.py: 37.17 m, worst point 83.4 % of the lock (left, s 16.16 m; rule <= 85 %), wall clearance min 0.452 m,
tape 0.07 m from the line, line heading 0.4 deg there. Planned lap (car speed profile, v_max 3.0, accel 1.5) at
a_lat 1.5 / 2.0 / 2.5: 19.10 / 17.21 / 16.01 s; today's centre line path_20261222.csv: 24.91 / 22.32 / 20.51 s.

GA vs TUM on this map: the TUM min-curvature line already uses the whole 85 % rule (84.5 % of the lock), so a GA
allowed the same limit ends on it exactly (results_car22dec_ga2_k1002/: GA2 = TUM to 0.001 s). With 1 % steering
margin (k_margin 0.99, this folder) the GA finds lines at 81-83 % of the lock, 0.6-1.5 % slower than TUM: the car
gets this one (margin on a new line). The gain over the centre line (-23 to -26 %) is the optimised line itself.

Predictions: pure_pursuit_driver.simulate() on the line (validated on 20 Dec: reproduces PP-1 / MPC-2 / MPC-2b),
two steering chains (0.20 + 0.08 s, 0.10 + 0.12 s), pose noise, race lookahead 0.8 / 2.2. XTE RMS / max m from
lap 2, flying lap s. On 21 Dec the car's errors were ~1.3x these for PP and ~2x for the MPC (localisation noise);
lap times matched within ~3 %. No tyre grip in the model.

| run | line | PP rms / max, lap | MPC rms / max, lap |
|---|---|---|---|
| 1.0 const | centre | 0.037-0.049 / 0.11-0.14, 39.9-40.2 s | 0.023-0.030 / 0.06-0.08, 39.9-40.1 s |
| 1.0 const | GA | 0.026-0.034 / 0.08-0.10, 36.9-37.0 s | 0.012-0.015 / 0.03-0.04, 37.0-37.1 s |
| 2.0 profile | centre | 0.065-0.083 / 0.16-0.20, 26.1-26.6 s | 0.024-0.037 / 0.07-0.10, 26.4-26.7 s |
| 2.0 profile | GA | 0.061-0.075 / 0.15-0.17, 21.3-21.6 s | 0.025-0.031 / 0.06-0.07, 21.5-21.7 s |
| 3.0 profile, accel 1.5 | centre | 0.075-0.093 / 0.16-0.22, 23.5-24.0 s | 0.025-0.039 / 0.06-0.09, 24.0-24.3 s |
| 3.0 profile, accel 1.5 | GA | 0.072-0.088 / 0.18-0.20, 18.3-18.6 s | 0.032-0.037 / 0.08-0.10, 18.5-18.7 s |
| 3.0 profile, accel 1.5, a_lat 2.0 | centre | 0.092-0.109 / 0.21-0.26, 21.0-21.6 s | 0.032-0.042 / 0.09-0.10, 21.5-21.9 s |
| 3.0 profile, accel 1.5, a_lat 2.0 | GA | 0.086-0.097 / 0.20-0.22, 16.5-16.8 s | 0.041-0.045 / 0.09-0.10, 16.7-16.8 s |
