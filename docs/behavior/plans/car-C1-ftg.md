Report: Ch. 4 (method) · Req: C1, P5, P9 · Written 9 Dec 2026, BEFORE any FTG car run

# Car step C1: Follow-the-Gap (`reactive_driver mode:=ftg`) on the real car

Goal (Gate A): FTG drives the team's track in AUTO at 0.3 → 0.5 → 0.7 m/s, and stops for one box, through the
team's own stack (mux, guard, supervisor, deadman). Nothing in the mux, guard, supervisor or launch changes: the
only new thing on the car is `mode:=ftg` in `reactive_driver.py` (car patch v2, byte-identical `ftg_core.py`).

Expected from the car-copy loop (`results/car-copy-loop.md`, synthetic track, NOT the team's): full laps at
0.3–0.7 m/s, no stop, wall clearance 0.12–0.16 m (wall driver 0.055–0.08 m); a centred box in the 1.1 m lane →
the car **stops** (no swerve), box gap ≥ 0.29 m at ≤ 0.7 m/s. Boxes are **not** tested at 1.0 m/s (contact in the
copy, Q11).

## 0. Before the car day (laptop, the evening before or the morning)
| # | Check | Pass | If not |
|---|---|---|---|
| 0.1 | Sync: `git fetch` the car repo; list commits after `742792c` | listed; Moatasem's 6 Dec+ work pushed (Q9) | patch on the head the Jetson really runs (ask Moatasem for it) |
| 0.2 | Car patch v2 re-applied on that head in `~/f1tenth_uj_car` (`ahmad/ftg-mode`) | `git am` clean | regenerate the patch (Claude) |
| 0.3 | Team self-tests in `~/f1tenth_uj_car`: `reactive_driver`, `auto_supervisor`, `driver_replay_grid` | 3 × PASS | stop: no car run with that patch |
| 0.4 | Our suite with `F1TENTH_CAR_REPO=~/f1tenth_uj_car` (contract test + car-copy team tests) | all pass, 0 skipped | stop |
| 0.5 | Moatasem agrees (Q1) and puts `ahmad/ftg-mode` on the Jetson **as its own branch** (he decides how; nothing is merged into `moatasem/real-car-tests`) | Jetson `git log --oneline -1` = our patch commit | no C1 |

## 1. On the car — same setup as the team's 5 Dec reactive runs
Every Jetson line starts with the team prefix
`cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && …`.
Terminals A (launch), C (joy), B (preflight, then supervisor), G (odometry monitor), D (driver), E (watch) exactly
as in the team's `SESSION_PLAN_2026-12-06.md` step 3. **Only terminal D changes:**

```bash
# terminal D: FTG instead of the wall driver (speed = the step's speed)
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && python3 tools/real_car_tests/reactive_driver.py --ros-args -p mode:=ftg -p speed_mps:=0.3
# terminal E: watch, disarmed, car on the start mark
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && ros2 topic echo /reactive_driver/status --field data
```
Per step the four speed values must match (A `max_speed_mps` = `auto_low_visibility_max_speed_mps`, `vesc_yaml`,
D `speed_mps`); the supervisor refuses a mismatch and applies its own brake gate. **REFUSED = do not work around it.**
| step | D `speed_mps` | A `max_speed_mps` = low-vis cap | `vesc_yaml` | `guard_speed_dependent` |
|---|---|---|---|---|
| 0.3 | 0.3 | 0.3 | `vesc_t3_erpm2780.yaml` | false |
| 0.5 | 0.5 | 0.5 | `vesc_t3_erpm4630.yaml` | false |
| 0.7 | 0.7 | 0.7 | `vesc_t3_erpm6480.yaml` | false |

## 2. Steps and pass criteria (fixed now, before the runs)
| step | what | pass | then |
|---|---|---|---|
| C1.0 | **Replay** (S4 on the day's data): one teleop or wall-driver lap recorded as usual, then on the Jetson `python3 tools/real_car_tests/reactive_driver.py --replay <run folder> --mode ftg` and `--mode wall` | straight parts \|steer\| < 0.10 rad on ≥ 90 % of counted scans; `NO_GAP` < 1 %; no more `UNKNOWN_ONLY` / `DEAD_END` than `wall`; at the upper-right corner ftg turns right no later than `wall` | fail → no AUTO FTG today; send both replay CSVs |
| C1.1 | **Disarmed check** (A–D running, car on the mark, not armed) | status: `mode ftg`, `selection GUARD_PASS`, `stop null`, desired steer \|δ\| < 0.05 rad on the straight | anything else → stop, send the status lines |
| C1.2 | **AUTO 0.3**, one lap, R1 ready | mark → mark; no contact, no KILL; at most 1 mux stop (re-arm in place) — 5 Dec wall driver: every segment ended in a guard stop; no `NO_GAP` / `DEAD_END` latch on the open track; no weaving: \|steer\| < 0.10 rad on the straights | 2 clean laps → C1.3 |
| C1.3 | **AUTO 0.5** | as C1.2 | → C1.4 |
| C1.4 | **AUTO 0.7** | as C1.2; first lap R1 ready at the upper-right corner and the hairpin | Gate A lap part ✔ |
| C1.5 | **One box at 0.5, then 0.7**: 0.25 m box centred on the bottom straight, ≥ 2 m after the start | the car stops before the box (driver `DEAD_END` or mux guard stop), gap car front → box ≥ 0.10 m (tape); no contact | Gate A ✔ |
| (C1.6) | 1.0 m/s laps, no box, only if 0.7 was clean and the brake gate passes (`vesc_t3_erpm9250.yaml`, `guard_speed_dependent:=true`, as the team's PP 1.0 step) | as C1.2 | optional |

## 3. Record, per run
- The supervisor's evidence folder name (`<stamp>_auto_reactive_v<speed>_...`); the driver's start line (shows `mode ftg`).
- Number of AUTO segments and the reason of each stop (`/control/status`), the box gap (tape) in C1.5.
- Video of C1.4 and C1.5.
- Afterwards on the Jetson: `reactive_driver.py --replay <folder> --mode ftg` (what it commanded vs what it would have).

## 4. Abort list
The team's list (`SESSION_PLAN_2026-12-06.md`, "Abort list") holds unchanged: any contact → stop the session; a stop
that should have happened and did not → stop the session; `ACTUATOR_GRAPH_OWNERSHIP_FAULT` / a second
`/exploration/drive` publisher; `WARN odom_consistency`; `/scan` < 25 Hz; VESC fault, battery < 11.1 V at rest;
people on the track. **FTG additions:** weaving on a straight (steering swings left-right more than once per
second) → release R1, back to the previous speed; the car heads at a wall without slowing → release R1, stop the
session.

## 5. After C1 passes
Push of the FTG patch to the team's repo: Moatasem decides, Zaid reviews (SPRINT "How a module gets merged").
