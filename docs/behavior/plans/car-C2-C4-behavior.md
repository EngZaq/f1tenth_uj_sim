Report: Ch. 4 (method) · Req: C2, C3, C4, N3c, F16c · Written 9 Dec 2026, BEFORE any behaviour-driver car run

# Car steps C2–C4: global path, planner and behaviour FSM on the real car

All three run in ONE driver, `behavior_driver.py` (car patch `2026-12-09-car-behavior-driver.patch`, on top of the
FTG patch), started by the supervisor with `--driver behavior`. It replaces the PP driver in terminal D of the team's
`SESSION_PLAN_2026-12-06.md` step 4; everything else (A launch with AMCL seeding, C joy, B preflight + supervisor,
F AMCL shadow, G odometry monitor) is the team's PP procedure **unchanged**, including the four matching speed values
and the brake gate. Only after C1 (FTG) passed. Same-day sync check first (C1 plan section 0, plus the behaviour
contract test: 7 copies byte-identical, `behavior_driver.py --self-test` PASS on the Jetson).

```bash
# terminal D: the behaviour driver (instead of pure_pursuit_driver.py); speed = the step's speed
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && python3 tools/real_car_tests/behavior_driver.py --ros-args -p path_csv:=$HOME/f1tenth_hw_evidence/maps_20261205/final/path/path_20261205.csv -p speed_mps:=0.3 -p v_avoid_mps:=0.3 -p lane_width_m:=1.1
# terminal E: watch (disarmed, car on the mark)
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && ros2 topic echo /behavior_driver/status --field data
# terminal B: supervisor
cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash && source tools/real_car_tests/local_env.sh && python3 tools/real_car_tests/auto_supervisor.py --driver behavior --note "C3 behavior 0.3 lap 1"
```

Expected from the sim (car-copy loop with the team's code, `results/car-copy-loop.md` part 3; Gym S9):
laps at 0.3–1.0 m/s with no stop, wall clearance 0.17–0.24 m (synthetic track); in the R 0.80 m hairpin the
planner takes a slightly wider line (AVOID without a box: the centreline needs 99 % of the right lock, the planner
keeps 5 % in reserve); a centred box in the 1.1 m lane → STOP well before the box; a box that leaves ≥ 0.10 m beside
the car at an offset ≤ 0.30 m → AVOID. **Inside ~1.2 m of a box the mux's 0.8 m check latches STOP even at speed 0
(operator re-arms).**

## Steps and pass criteria
| step | what | pass | then |
|---|---|---|---|
| C2 | **Shadow** (driver running, NOT armed; car pushed by hand or teleop lap with D running): path and pose | status `source planner`, `state FOLLOW`, `pose_reason null` on the whole lap; `offset 0.0` except the hairpin; `std_xy` ≤ 0.10 | → C3 |
| C3.1 | **AUTO 0.3**, no boxes, one lap | mark → mark, one AUTO segment; no contact, no KILL; at most 1 mux stop; states only FOLLOW / AVOID / RETURN; AVOID only at the hairpin | → 0.5, then 0.7 |
| C3.2 | **1 box off-centre** on the bottom straight: box centre 0.35 m to one side of the path line (as the Gym boxes); the planner should shift 0.15–0.30 m to the other side. 0.3, then 0.5 | AVOID → RETURN → FOLLOW past the box, gap car → box ≥ 0.05 m (tape / video), no contact | Gate B ✔ |
| C3.3 | **1 box centred**, 0.3 | STOP before the box, gap ≥ 0.20 m, no contact (mux latch expected if within ~1.2 m) | — |
| C4.1 | **Pose fault**: during an AUTO lap at 0.3, Ctrl-C terminal F (AMCL) on the bottom straight | within 1.5 s: `state FALLBACK`, `source ftg`, `pose_reason AMCL_STALE`; FTG keeps driving, no contact; release R1 at the mark | → C4.2 |
| C4.2 | 1–2 boxes off-centre, 0.3–0.5, filmed, 3 runs | each run: every box AVOID → FOLLOW or STOP without contact | Gate C ✔ |

## Record
Supervisor evidence folder (`<stamp>_auto_behavior_v<speed>_...`, the bag has `/behavior_driver/status` and
`/amcl_shadow/pose`), the state changes printed in terminal D, box gap (tape), video of C3.2, C4.1, C4.2.

## Abort list
The team's list (`SESSION_PLAN_2026-12-06.md`) unchanged, plus: `state` flips between FOLLOW and FALLBACK more than
once per lap without a fault → stop, send the status log; the car steers toward a box it has seen (state AVOID with
the wrong sign) → release R1, stop the session.

## After it passes
Push of `behavior_driver.py` + the vendored copies + the supervisor entry: Moatasem decides, Zaid reviews (questions
Q1, Q4 `blocked_action`, Q8 `DRIVERS` entry).
