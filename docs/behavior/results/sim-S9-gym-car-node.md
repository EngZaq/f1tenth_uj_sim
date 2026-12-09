Report: Ch. 4 · Req: S9 (R4c), F16c, N3c · Gym runs on Ahmad's laptop, 9 Dec 2026 13:38–14:23

# S9: the car's own behaviour driver node in the Gym

Setup and pass criteria (written before the runs): `plans/sim-S9-gym-car-node.md`. Node: `~/f1tenth_uj_car`
`tools/real_car_tests/behavior_driver.py` unchanged (car patch + fix1), path `reference/generated/sim_race_path.csv`
(team format, 699 points, 34.94 m), 0.5 m/s, 0.4 m/s off the line, lane 1.1 m, steering 0.349 / 0.315 rad;
`car_contract_shim.py` for AUTO status, relay and the pose fault. No bag recorded; evidence = the node's and the
shim's state lines, `ros2 topic info / hz`, the Gym collision topic and Ahmad's observation.

## Run A1 (13:38, before fix1) — found a design gap
FOLLOW → AVOID → RETURN → FOLLOW (box 1); pose fault → FALLBACK, back; box 2 avoided; then **STOP for 15 s with a
good pose** (planner STOP). Cause: the planner's DEAD_END latch / a Tracker refusal left the FSM waiting for a free
path that never came. Fixed (`sim-s9-fix`, `car-behavior-driver-fix1`): DEAD_END not latched inside the behaviour
driver; Tracker refusal → FTG. Unit tests added.

## Results after the fix
| # | Run | Criterion | Result | |
|---|---|---|---|---|
| 1 | A2: 3 boxes off-centre, pose fault 20 s after the first move, 6 s | ≥ 2 laps, 0 collisions | ~5.8 laps in 441 s (lap ≈ 75.8 s); no collision seen (Ahmad: no reset) | ✔ |
| 2 | A2 | each box AVOID → RETURN → FOLLOW or STOP without contact | 18 / 18 box passes AVOID → RETURN → FOLLOW; no STOP in 441 s | ✔ |
| 3 | A2 | FALLBACK ≤ 0.5 s after the fault start; planner again ≤ 2.5 s after its end; no STOP > 2 s | FALLBACK 0.6–0.7 s after the start (**missed by 0.1–0.2 s**: pose-age limit 0.2 s + FSM wait 0.3 s + one tick; the command during the wait is FTG's, the car does not stop); planner again 1.1 s after the end; no STOP | ✘ (recorded, criterion not changed) |
| 4 | A2 | 1 `/exploration/drive` publisher; status ≥ 18 Hz | 1 publisher; 19.96–20.00 Hz | ✔ |
| 5 | B: one centred box, ×3 | STOP before the box, stays STOP, no collision | FOLLOW → AVOID → STOP (BLOCKED) 0.75–0.95 s later, stayed STOP; collision topic printed nothing; car ~2 m before the box (screenshot). One run flickered STOP → AVOID → STOP within 0.85 s (a 0.1 s free plan) | ✔ |
| 6 | C: as B, `blocked_action ftg` | STOP, then FALLBACK ~3 s later; FTG stops or passes, no collision | FOLLOW → AVOID → STOP → **FALLBACK exactly 3.0 s later**; FTG drove up to the box and stopped beside / in front of it (screenshot); 1 publisher; no collision reported | ✔ |

An earlier attempt at run C had **two driver nodes running at once** (one `stop`, one `ftg`): the shim saw their
status alternate every 50 ms. Setup error, discarded; on the car the supervisor refuses more than one
`/exploration/drive` publisher.

## What this shows / does not show
- Shows: the car node runs unchanged in ROS (parameters, TF lookups incl. the pose at the scan stamp, 20 Hz timer,
  status JSON), avoids off-centre boxes lap after lap, stops for a centred box, hands over to FTG on a pose fault and
  comes back, and `blocked_action ftg` hands over after exactly 3 s.
- Does not show: the team mux guard (the shim has none — the car-copy loop covers it), the car's brakes, AMCL noise,
  LakiBeam silent beams. Gym car geometry differs (wheelbase 0.33 vs 0.26 m), which may explain the car running
  close to the outside edge in bends (Ahmad's observation) — to check with a `wheelbase_m` setting.
- Track rule (Ahmad 13:55): the real track changes every race → next: lane limits from the race map, per point.
