Report: AI project, Ch. results · Written 12 Dec 2026, BEFORE any Gym run

# G1: the GA line driven by the car's Pure Pursuit in the Gym (real hall map)

What runs: `~/f1tenth_uj_car/tools/real_car_tests/pure_pursuit_driver.py` (branch `moatasem/real-car-tests`),
**unchanged**, on the exported lines of `tools/ai_racing_line/results/`, in the Gym on the **real hall map**
(`maps_20261210`, specks removed = the walls the lines were planned against). The shim
`tools/behavior/car_contract_shim.py` (Ahmad, S9) gives the AUTO_ACTIVE status and forwards `/exploration/drive` to
`/drive` with the car's caps. Runs above 1.5 m/s use `gym/pp_sim_fast.py`, which starts the SAME car file with its
1.5 m/s ceiling raised in memory (sim only).

Question: does the car's controller turn the GA's planned lap gain into a real lap gain, and does it stay on the line?

Offline pre-check (`closed_loop_check.py`, our own PP copy + kinematic car with the measured 0.26 s steering delay;
`results/closed_loop_check.json`): ≤ 1.5 m/s every line is followed (XTE ≤ 0.05 m for GA / TUM). At 3 m/s the PP
**default** (`steer_delay_s` 0) fails (XTE 0.39–0.80 m, the car's 0.4 m stop rule fires in D / E, also for TUM);
with `steer_delay_s:=0.25` (Moatasem, 11 Dec) every line is followed (XTE ≤ 0.24 m). So runs above 1.5 m/s use 0.25.

Known differences to the car (not fixable in the Gym): Gym wheelbase 0.33 m vs 0.26 (PP uses 0.26 from
vehicle_params), Gym tyre model / brakes / no steering delay, true pose (no AMCL), no mux swept-path guard.

## Pass criteria (fixed now)
For each run: 3 flying laps after the standing lap (lap 1 not counted).
| # | Pass |
|---|---|
| P1 | 0 collisions (Gym resets / collision print), PP never stops publishing (`pp_stop_reason_ticks` empty) |
| P2 | max \|XTE\| ≤ 0.15 m at ≤ 1.5 m/s, ≤ 0.30 m at 3 m/s; front-bumper clearance ≥ 0.25 m |
| P3 | flying lap within 10 % of the planned lap (PP's own `lap_time_s` in its start log) |
| P4 (the result) | GA flying lap < TUM flying lap in the same scenario (G-B and G-C); difference reported either way |

## Runs (in this order; stop at the first failed P1)
| Run | Line CSV (`tools/ai_racing_line/results/`) | PP parameters |
|---|---|---|
| G-A0 | driven lap `reference/real_car/maps_20261210/path_20261210.csv` | `speed_profile:=true v_max_mps:=1.0` |
| G-A1 | `ga_line_A_car_today.csv` | same |
| G-B-tum | `tum_mincurv_line_B_cap_1p5.csv` | `speed_profile:=true v_max_mps:=1.5` |
| G-B-ga | `ga_line_B_cap_1p5.csv` | same |
| G-C-tum | `tum_mincurv_line_C_3mps_lat1p5.csv` | fast wrapper, `v_max_mps:=3.0 a_lat_mps2:=1.5 a_accel_mps2:=1.5 a_brake_mps2:=1.5 steer_delay_s:=0.25` |
| G-C-ga | `ga_line_C_3mps_lat1p5.csv` | same |

## Commands (laptop, each block in its own terminal, after `uj`)
```bash
# T1: Gym on the real hall map, car on the first point of the line (change LINE per run)
cd ~/f1tenth_uj_sim && TRACK=hall LINE=tools/ai_racing_line/results/ga_line_B_cap_1p5.csv zsh scripts/run_sim_line.zsh
# T2: shim (car caps; max_speed 1.5 for A/B, 3.0 for C)
cd ~/f1tenth_uj_sim && python3 tools/behavior/car_contract_shim.py --ros-args -p max_speed:=1.5
# T3: logger (same LINE; one out folder per run)
cd ~/f1tenth_uj_sim && python3 tools/ai_racing_line/gym/lap_logger.py --line tools/ai_racing_line/results/ga_line_B_cap_1p5.csv --out /tmp/gym_G-B-ga
# T4a: the car's PP, unchanged (runs A / B)
cd ~/f1tenth_uj_car && python3 tools/real_car_tests/pure_pursuit_driver.py --ros-args \
  -p path_csv:=$HOME/f1tenth_uj_sim/tools/ai_racing_line/results/ga_line_B_cap_1p5.csv \
  -p map_frame:=car_map -p base_frame:=ego_racecar/base_link -p speed_topic:=/ego_racecar/odom \
  -p speed_profile:=true -p v_max_mps:=1.5
# T4b: runs C (3 m/s, sim only): same car file through the ceiling wrapper
cd ~/f1tenth_uj_sim && python3 tools/ai_racing_line/gym/pp_sim_fast.py --car-repo ~/f1tenth_uj_car --ceiling 3.5 --ros-args \
  -p path_csv:=$HOME/f1tenth_uj_sim/tools/ai_racing_line/results/ga_line_C_3mps_lat1p5.csv \
  -p map_frame:=car_map -p base_frame:=ego_racecar/base_link -p speed_topic:=/ego_racecar/odom \
  -p speed_profile:=true -p v_max_mps:=3.0 -p a_lat_mps2:=1.5 -p a_accel_mps2:=1.5 -p a_brake_mps2:=1.5 -p steer_delay_s:=0.25
```
Let it do 4 laps (lap 1 = standing start), then Ctrl-C T4, T3 (prints + writes the summary), T2, T1.
If PP prints `NO_POSE` / `POSE_STALE`: check `ros2 run tf2_ros tf2_echo car_map ego_racecar/base_link` (the shim
publishes `car_map -> map`; the Gym publishes `map -> ego_racecar/base_link`), as in Ahmad's S9.

Send back: every `/tmp/gym_G-*/summary.json`, the PP start line (planned lap), collisions seen, one screenshot per
scenario.

# G2: the same on the Gym technical track (written 12 Dec, BEFORE any run)

Lines: `tools/ai_racing_line/results_gym_technical/` (35.3 m, track ~1.47 m, corridor 0.21-0.64 m). T1 becomes
`TRACK=technical LINE=<line> zsh scripts/run_sim_line.zsh`; the logger needs `--map maps/uj_technical_loop_v1.yaml`;
T2-T4 as in G1 with the technical CSVs.

Predictions from the offline closed-loop check (`results_gym_technical/closed_loop_check.json`), to be confirmed or
refuted by the Gym:
| Run | Line | PP parameters | Prediction |
|---|---|---|---|
| G2-B-tum / G2-B-ga | `*_line_B_cap_1p5.csv` | `v_max_mps:=1.5` | both clean, XTE <= 0.10 m; GA flying lap ~0.1 s faster (22.43 vs 22.53 s) |
| G2-C-tum / G2-C-ga | `*_line_C_3mps_lat1p5.csv` | fast wrapper, 3.0 m/s, `steer_delay_s:=0.25` | both clean, XTE ~0.18 m, clearance ~0.33 m; GA ~0.2 s faster |
| G2-C-ga-nocomp | GA C line | same, `steer_delay_s:=0.0` | **fails**: XTE > 0.4 m -> PP stops publishing |
| G2-D-ga | `ga_line_D_3mps_lat3.csv` | 3.0 m/s, `a_lat_mps2:=3.0`, `steer_delay_s:=0.25` | marginal: clearance ~0.15 m |
Pass criteria P1-P4 as in G1. A prediction that fails in the Gym is a result too (the offline model is wrong
there): record it, do not tune the run until it passes.

## G2 update after G2-B (12 Dec 11:45, before the 3 m/s runs)
The Gym has NO steering delay (Ahmad, S9), so the 3 m/s predictions above (made with the measured 0.26 s delay)
cannot be tested by the Gym as it is, and `steer_delay_s 0.25` there would compensate a delay that does not exist.
`gym/delay_relay.py` adds the measured delay between PP and the shim (PP output remapped to `/pp/drive`).
3 m/s runs, in this order (fast wrapper, `v_max_mps 3.0 a_lat_mps2 1.5 a_accel_mps2 1.5 a_brake_mps2 1.5`, shim
`max_speed 3.0`, C lines):
| Run | delay_relay | PP `steer_delay_s` | Prediction (offline check) |
|---|---|---|---|
| G2-C-ga-nodelay / G2-C-tum-nodelay | 0.0 | 0.0 | both clean (no delay anywhere) |
| G2-C-ga-delay / G2-C-tum-delay | 0.26 | 0.0 | **both fail**: XTE > 0.4 m -> PP stops (0.48 / 0.41 m predicted) |
| G2-C-ga-comp / G2-C-tum-comp | 0.26 | 0.25 | both clean, XTE ~0.18 m, clearance ~0.33 m, GA ~0.2 s faster |
