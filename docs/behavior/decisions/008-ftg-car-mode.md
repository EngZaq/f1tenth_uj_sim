Report: 3.7.4 · Req: F3, F4, S3

# 008 — Follow-the-Gap on the car: a mode of the team driver, short dropouts filled, pure-pursuit steering

Date: 6 Dec 2026 · Builds on decisions 005 (team mux) and 006 (no return = blocked). The sim keeps 001–006 unchanged.

## Context
- External review (5 Dec), reproduced with our `ftg_core` and `ftg_car.yaml` on a synthetic LakiBeam scan (1440 beams, 0.25°): with no return = blocked, **one silent beam at 0°** splits the forward gap. Centred car: 1.1 m lane 0.000 → −0.292 rad; 2.2 / 2.6 m lanes → +0.315 rad (full lock). LakiBeam MEASURED: centre ±5° only 67.5 % valid, front ±20° 0.76 (hall) / 0.23 (corridor) (team `LIDAR_SETTINGS_REVIEW_2026-12-04.md`).
- Our F5 sent the aim beam's angle as the wheel angle: a point 3 m ahead at 10° → 0.175 rad, where rear-axle pure pursuit needs 0.030 rad (review W5). The car has 0.15–0.35 s steering delay and 2–5° play.
- The team's `reactive_driver.py` (`moatasem/real-car-tests` @ `28d1db1`) is the only node the supervisor arms on `/exploration/drive`. It already does AUTO_ACTIVE gating, a 0.5 m/s² ramp, latching, per-side caps, the mux's own swept-path pre-check, a status topic and bag replay, behind a pluggable `gap_desired(a, r, p) -> (steer | None, info)`.

## Options
1. Our own FTG node on `/exploration/drive` (old N1b): needs a supervisor change, our own gating / ramp / status, and still meets the mux latch.
2. **Our FTG as a third mode of the team driver (`mode:=ftg`)**, calling one function of ours.
3. Drop our FTG on the car and use the team's gap mode (it has the same silent-beam bug: −0.074 rad with 1 silent beam in a 1.1 m corridor).

For the silent beams: (a) leave as is; (b) interpolate (rejected in decision 001); (c) unknown = free (rejected in decision 006); (d) **fill only short runs with the nearer neighbour**.

## Decision
- Option 2 with (d) and pure pursuit:
  - `fill_short_unknown` (F1b), parameter `fill_unknown_max`: 0 in the sim, 6 beams (1.5°) on the car, PROPOSED until the bag replay (P9).
  - `steer_to_target` (F5b), parameter `steer_mode`: `angle` in the sim, `pursuit` on the car (`lidar_x` 0.215 m, `wheelbase` 0.26 m, `pursuit_max_dist` 1.2 m).
  - `ftg_desired(angles, ranges, p)`: the team driver's contract; speed stays with the team driver.
- `ftg_core.py` stays in our repo; the car gets a vendored copy in one PR to `reactive_driver.py` (SPRINT "How FTG gets merged").

## Why
- Filling with the nearer neighbour only lowers ranges, so it cannot create a gap that is not there; long dropouts stay blocked.
- Pursuit is the wheel angle that reaches the point; it is the same law as the team's gap mode, so both drivers can be compared fairly.
- Being a mode of the team driver removes review items M1 (supervisor), M2 (gating, ramp), W3 (mux latch: pre-check built in), W4 (speed = mux cap) by construction, with no change to the mux, guard or supervisor.
- The sim is unchanged: sim YAML keeps `angle` and fill 0; offline laps at 0.4189 rad are 4/4 in 40.0–40.1 s before and after.

## Consequences
- On the car FTG runs at the team driver's constant `speed_mps`; our `speed_rule` is used only in the sim and the shadow node.
- In bends FTG runs ~0.17 m off the lane centre (wall following ~0.06 m) in the team's closed-loop model: acceptable for the fallback, measured on real bags in P9.
- Open: long dropouts (P3b), the final `fill_unknown_max` (P9), Moatasem's acceptance of `mode:=ftg` (SPRINT question 1).

## Evidence
- `tests/behavior/test_ftg_car_mode.py` (24 tests) + all older tests: `256 passed, 15 subtests passed` (workspace, 6 Dec). Review lane table → |steer| < 0.05 rad and moving, for 0–4 silent beams in 1.1 / 2.2 / 2.6 m lanes.
- Inside the team driver with the car YAML: 1.1 m corridor, 0 / 1 / 3 silent beams → 0.000 rad, `GUARD_PASS`; oval R 1.2 both ways at 0.3 / 0.7 / 1.0 m/s with steering 0.15 s late → full laps, no stop, max offset 0.167–0.175 m.
- Proof of concept 5 Dec: `sprint/tools/behavior/poc_ftg_in_team_driver.py`.
