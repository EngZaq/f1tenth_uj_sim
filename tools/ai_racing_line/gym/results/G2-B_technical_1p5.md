Report: AI project, results · Gym runs on Zaid's laptop, 12 Dec 2026 11:24-11:41 · plan: ../GYM_PLAN.md section G2

# G2-B: GA vs TUM line at 1.5 m/s on the Gym technical track, driven by the car's own Pure Pursuit

Setup: `scripts/run_sim_line.zsh TRACK=technical`, `car_contract_shim.py max_speed 1.5`, car file
`pure_pursuit_driver.py` (f1tenth_uj `moatasem/real-car-tests`, unchanged) with `speed_profile true v_max 1.5`
(PP defaults a_lat 1.5, accel 0.5, brake 1.0), `lap_logger.py` (20 Hz, Gym truth pose). Lap 1 = standing start.

| | GA (`ga_line_B_cap_1p5.csv`) | TUM (`tum_mincurv_line_B_cap_1p5.csv`) |
|---|---|---|
| PP planned lap (start log) | 22.4 s | 22.5 s (expected) |
| Flying laps 2-7 (s) | 22.30, 22.35, 22.30, 22.35, 22.30, 22.30 | 22.45, 22.45, 22.50, 22.45, 22.45, 22.50 |
| **Flying lap mean** | **22.317 s** | **22.467 s** |
| Max / RMS XTE | 0.080 / 0.037 m | 0.072 / 0.032 m |
| Max heading error | 8.8 deg | 7.3 deg |
| Min clearance rear / front | 0.380 / 0.396 m | 0.390 / 0.404 m |
| PP stop reasons | none | none |

Result: GA 0.150 s (0.67 %) faster per flying lap. Every GA lap is faster than every TUM lap (6 vs 6,
Mann-Whitney U = 0, two-sided p = 0.002) - but the Gym is deterministic, so lap-to-lap spread is mostly the
logger's 0.05 s tick, not independent noise: repeat with restarts / pose noise before quoting a p-value.

Pass criteria (GYM_PLAN P1-P4): P1 no PP stops (collisions: none reported) ✔; P2 XTE <= 0.15 m, front clearance
>= 0.25 m ✔ both; P3 flying lap within 10 % of planned ✔ both (GA -0.4 %, TUM -0.1 %); P4 GA < TUM ✔.

Against the predictions (written before the run): both clean with XTE <= 0.10 m ✔; GA faster ✔. Offline closed-loop
predicted 22.50 / 22.58 s (no delay compensation, 0.26 s delay modelled); the Gym (no steering delay) is 0.2 s
faster for both and the GA-TUM gap is 0.15 s (planned 0.10 s, predicted 0.07 s).
