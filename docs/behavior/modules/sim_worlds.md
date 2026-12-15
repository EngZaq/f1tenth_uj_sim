Report: 3.7.4, Ch. 4 (test method) · Req: F3, F4

# Sim test worlds (`tools/behavior/sim_worlds.py`)

Narrow and wide test tracks. Every behaviour module passes on all of them before it goes to the car (decision 011). They run in the car-copy loop (`car_copy_core.run`) with the team's real `Driver`, `swept_path_guard` and `auto_path_gate`, the measured brakes and steering delay, and 2 % silent beams.

| World | Lane | What it tests |
|---|---|---|
| lane 1.1 m | 1.1 | the team's usual lane, the 12 Dec runs (regression) |
| lane 1.5 m | 1.5 | in between |
| lane 2.0 m | 2.0 | the 13 Dec circle track |
| lane 2.5 m | 2.5 | wider than the circle track |
| lane 2.0 m + 2 boxes | 2.0 | boxes 0.25 m, at 30 % (right side) and 72 % (left side) of the lap |
| room 2.5 m, 2 pockets | 2.5 | the outer wall opens into 1.2 m deep recesses at 10–20 % and 55–62 % of the lap (the 13 Dec runs aimed into such pockets) |

Shape: an island of 3.0 × 1.4 m with R 0.6 m corners (from the 13 Dec photo, approximate), centreline corners R = 0.6 + lane / 2 ≥ 1.15 m, driven counter-clockwise with the island on the left. It is **not** the real track: there is no map of it yet (Q7).

## Functions
- `circle_centre(lane)` → the counter-clockwise centreline (rounded rectangle, 5 cm steps). Corner radius grows with the lane so both walls stay parallel to it.
- `outer_with_pockets(centre, lane, pockets, depth)` → the outer wall, stepped back by `depth` over the given lap fractions. A per-point offset is used rather than extra boxes, so the pocket's side walls come out of the same polyline with no gaps.
- `make_world(name, lane, boxes, pockets)`, `box_on_lane(centre, lane, frac, side)`, `world_set()` → the six worlds above.
- `steer_wiggle(steer, hz, window_s)` → the std of steering minus its 2 s moving average: the back-and-forth part. A steady turn or a slow ramp gives ~0, unlike the plain std.
- `run_world(spec, Driver, guard, gate, params, v, laps, …)` → one closed-loop run: outcome, time, laps, closest wall / box, wiggle.
- CLI: `python3 tools/behavior/sim_worlds.py --quick` (FTG base / Fix 1 / Fix 2 on all six worlds), or `--set K=V` for one setting.

## Test evidence (15 Dec, cloud)
- `tests/behavior/test_sim_worlds.py`: 9 passed, 12 subtests. With `F1TENTH_CAR_REPO` (`ahmad/ftg-deep-aim`), the closed-loop FTG lap in the 1.1 m lane is DONE.
- What the tests check:
  - the lane width measured by raycast is ±3 cm of nominal, both sides, at three places
  - the lap is counter-clockwise, with the island on the left
  - corners are drivable (≥ R_min 0.80 m + 0.3 m)
  - the pockets open the wall by 1.2 m and only there
  - the boxes lie fully inside the lane
  - wiggle: 0 for a constant turn, A/√2 for a sine, ~0 for a ramp, nan when too short or empty
- Whole sim suite: 358 passed, 22 skipped (without the car repo).
- Results: `results/sim-worlds-ftg-20261215.md`.
