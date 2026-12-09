Report: Ch. 4 (method) · Req: S9 (R4c), F16c, N3c · Written 9 Dec 2026, BEFORE the run

# S9: the car's own behaviour driver node in the Gym

What runs: `~/f1tenth_uj_car/tools/real_car_tests/behavior_driver.py` (car branch `ahmad/ftg-mode` + car patch
`2026-12-09-car-behavior-driver.patch`), **unchanged**, on the team-format path `reference/generated/sim_race_path.csv`
(S5), with the car's limits (left 0.349 / right 0.315 rad, lane 1.1 m, 0.5 m/s, 0.4 m/s off the line).
`tools/behavior/car_contract_shim.py` stands in for the mux side (AUTO_ACTIVE status, `/exploration/drive` →
`/drive` with the car caps, TF `car_map → map` that stops during the pose fault).
The car-copy loop already ran the same driver code with the team's real mux guard and measured brakes
(`results/car-copy-loop.md`, part 3); this run checks what that loop cannot: the **ROS node** (topics, TF, timers,
parameters, status JSON) in a running simulator.

Known differences to the car (not fixable in the Gym): Gym car wheelbase 0.33 m (driver assumes 0.26), Gym laser
position vs the driver's 0.215 m, Gym scans have no silent beams, Gym brakes much harder, no swept-path guard in the
shim (the driver's own guard pre-check still runs).

## Pass criteria (fixed now)
| # | Run | Pass |
|---|---|---|
| 1 | A: 3 boxes off-centre (default `run_sim_boxes.zsh`), pose fault 20 s after the first move for 6 s | ≥ 2 laps, **0 collisions** |
| 2 | A | each box: AVOID → RETURN → FOLLOW, or STOP (no contact); written down per box |
| 3 | A | fault: state → FALLBACK (source ftg) within 0.5 s of the fault start; back to a planner state (FOLLOW / AVOID / RETURN) within 2.5 s after it ends; no STOP longer than 2 s in the fault |
| 4 | A | `ros2 topic info /exploration/drive` = 1 publisher; `/behavior_driver/status` ≥ 18 Hz |
| 5 | B: one centred box (`BOXES="8,0.0,0.25"`) | state STOP before the box, stays STOP, speed 0, **no collision** |
| 6 | C: as B with `-p blocked_action:=ftg` | STOP, then FALLBACK (ftg) about 3 s later; FTG stops or passes without collision |

## Commands (laptop; each block in its own terminal, after `uj`)
```bash
# T1: Gym with boxes (run A: default boxes; run B / C: BOXES="8,0.0,0.25" zsh scripts/run_sim_boxes.zsh)
cd ~/f1tenth_uj_sim && zsh scripts/run_sim_boxes.zsh
# T2: shim (run A: fault on; run B / C: drop -p fault_start_s)
cd ~/f1tenth_uj_sim && python3 tools/behavior/car_contract_shim.py --ros-args -p fault_start_s:=20.0 -p fault_len_s:=6.0 -p log_csv:=/tmp/s9_runA.csv
# T3: the car's driver, unchanged (run C: add -p blocked_action:=ftg)
cd ~/f1tenth_uj_car && python3 tools/real_car_tests/behavior_driver.py --ros-args -p path_csv:=$HOME/f1tenth_uj_sim/reference/generated/sim_race_path.csv -p map_frame:=car_map -p base_frame:=ego_racecar/base_link -p speed_topic:=/ego_racecar/odom -p scan_topic:=/scan -p speed_mps:=0.5 -p v_avoid_mps:=0.4 -p lane_width_m:=1.1
# T4: checks while it drives
ros2 topic info /exploration/drive && timeout 5 ros2 topic hz /behavior_driver/status
```
Stop: Ctrl-C T3, then T2 (the shim sends speed 0 for 0.3 s), then T1.
Send back: the T2 state lines, `/tmp/s9_run*.csv`, T4 output, and the count of laps / collisions you saw.
