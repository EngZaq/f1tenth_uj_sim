Report: 3.7.4 · Req: F3, F4, S3

# 006 — On the car, a LiDAR beam with no return counts as blocked

Date: 3 Dec 2026 · Supersedes decision 001 for the car only (the sim keeps 001).

## Context
- Decision 001 made `inf` (no return) **free space** at `max_range`. That is right in the Gym, where `inf` only means "nothing within range".
- On our LakiBeam, about **82 % of the front beams (±20°) return a value**, so about 18 % do not, even with walls close (team notes `LAKIBEAM_MANUAL_ENGINEERING_FINDINGS_2026-11-05.md`, l. 65). A wall that returns nothing looks like an open gap.
- The team's `reactive_driver.py` (gap mode) and the mux treat an invalid return as **unknown = blocked** (`moatasem/real-car-tests`).
- Test scene: walls at 0.9 m, a real opening at ±25° 4 m deep, and the right wall (−90…−35°) returning nothing. With the old rule, Follow-the-Gap steers **full right (−0.315 rad), into the wall**. With the new rule it goes **straight (|steer| < 1°) through the real opening**.
- Found on the way: smoothing averaged blocked beams (0) into their neighbours. That made fake near points (0.18 m) at every blocked/valid edge, and the bubble around them (~54°) wiped out the real gap, so the car stopped.

## Options
1. Keep `inf` = free on the car. Simple, but the car aims at walls it can't see.
2. `inf` = a fixed short range (e.g. 1 m). Halfway, but it invents a distance.
3. **`inf` = blocked (0), behind a parameter, and smoothing over valid beams only.** Same rule as the team's driver and mux.

## Decision
Option 3.
- New parameter `no_return_free` (bool): `true` in `ftg_sim.yaml`, `false` in `ftg_car.yaml`. A test checks the car file says `false`.
- `preprocess` smooths over valid (> 0) neighbours only, and blocked beams stay exactly 0. This applies in the sim and on the car.

## Why
- An unseen wall must never be a target. Missing a gap costs speed, but hitting a wall costs the car.
- It matches the team's rule, so our shadow output and their `reactive_driver` can be compared fairly.
- Sim results are unchanged: offline laps at 0.4189 rad give a lap on 4/4 starts in 40.0–40.1 s, the same as on 1 Dec.

## Evidence
- `tests/behavior/test_ftg_core.py`: 157 passed. The 5 new tests are: all-inf blocked, smoothing keeps zeros with no fake near point, the dropout scene (old rule → −0.315 into the wall; new rule → straight), all-inf stops, and the car YAML has `no_return_free: false`.
- Offline laps at car settings (0.315 rad, 0.3 m/s), both rules: 4/4 starts, no crash, no stall, 0.69 laps when the harness's 80 s limit ends the run (0.3 m/s × 80 s = 24 m).

## Open
- In a wide hall, far walls beyond the LakiBeam's reach will read as blocked too. Follow-the-Gap may then find no gap and stop. This will be checked on real bags `174200` (corridor) and `171417` (hall lap) in D1.
