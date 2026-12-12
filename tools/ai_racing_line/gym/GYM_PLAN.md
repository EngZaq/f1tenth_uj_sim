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
cd ~/f1tenth_uj_sim && LINE=tools/ai_racing_line/results/ga_line_B_cap_1p5.csv zsh scripts/run_sim_real_hall.zsh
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
