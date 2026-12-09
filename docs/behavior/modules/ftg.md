Report: 3.7.4 · Req: F3, F4

# Follow-the-Gap (M3): the map-free fallback planner

Purpose: steer into the largest free gap in the LiDAR scan. No map or localization needed, so the car can always fall back to it.
Code: `tools/behavior/ftg_core.py` (NumPy, no ROS) · tests: `tests/behavior/test_ftg_core.py`
Stage status: sim ✔ (offline laps; Gym run 3 without boxes: 9 laps; Gym run 4 with 3 boxes: 20.5 laps, 0 contacts) · bag – · shadow – · car –

Pipeline per scan (`ftg_step`): `preprocess` → `extend_disparities` → `apply_bubble` → `max_gap` → `aim_index` → `steer_from_index` → `speed_rule`.

## Functions

### F1 `preprocess(ranges, angle_min, inc, fov_deg, max_range, smooth_n=1, no_return_free=True) -> (r, i0)`
- Keeps only the beams within ±fov/2 of straight ahead. Bad beams are fixed: NaN or ≤ 0 becomes 0 (blocked), +inf becomes `max_range` (free). Values are clipped, then smoothed with a moving average. `i0` maps a kept beam back to its angle.
- Why: a NaN is an unknown range, so it is treated as blocked (safe), while inf means "no return within range", so it is treated as free (decision 001). Smoothing is a convolution, not a loop.
- Tests (28 Nov, workspace): 10 cases: FOV crop and i0 angle, bad beams, all inf, all NaN, empty scan, inc = 0, FOV outside the scan, one beam, even window, spike averaged, input not modified.
- **Changed 3 Dec (decision 006):** `no_return_free=False` (car) turns +inf into 0 (unknown = blocked, the team's rule). Smoothing now averages valid (> 0) neighbours only, and blocked beams stay exactly 0. Why: the old average smeared zeros into fake near points (0.18 m), whose bubble (~54°) erased the real gap. Tests: all-inf blocked; blocked/valid edge stays 0 / 3.0 m.

### F2 `apply_bubble(r, inc, car_radius) -> r`
- Finds the closest beam with range > 0 and zeros every beam within ±ceil(atan(car_radius / d) / inc) of it. Returns a new array.
- Why: an angular half-width atan(R/d) covers the car's width at the obstacle's distance, so the bubble shrinks with distance. A fixed beam count would be too wide far away and too narrow close up.
- Tests (28 Nov, workspace): 7 cases: width = formula (46 beams for R = 0.2 m at 1 m), farther gives a smaller bubble, existing zeros ignored, closest beam at the array edge, very close obstacle blocks all, all-zero or empty input, input not modified.

### F2b `extend_disparities(r, inc, half_width, threshold) -> r` (added 1 Dec)
- At every corner edge (neighbouring beams differ by more than `threshold`), copies the nearer range over the beams that cover `half_width` on the far side. It only ever lowers ranges.
- Why: the deepest beam of a gap usually sits right at the inside edge of a corner. Aiming there made the car clip the corner in sim run 1. This is the standard F1TENTH "disparity extender" (decision 003). It loops over edges (a handful per scan), not over beams.
- Tests (1 Dec, workspace): 8 cases: edge extended on both sides with the right beam count (57 beams at 1 m for 0.25 m), small steps untouched, only lowers, zero-range edge ignored, empty/one beam, input not modified, aim moves away from a corner edge.

### F3 `max_gap(r, min_free) -> (start, end) | None`
- Returns the start and end index (inclusive) of the longest run of beams with range > `min_free`. Ties go to the first run (rightmost). Returns None if no beam is free.
- Why: run edges come from `np.diff` on the padded free-mask, so there is no loop over 721 beams.
- Tests (28 Nov, workspace): 7 cases: longest run, tie, strict threshold, all free, run at the end, one beam, empty or all blocked. Pipeline test: box straight ahead at 1.5 m means the chosen gap excludes 0°.

### F4 `aim_index(r, start, end, mode="farthest", tol=0.05) -> int`
- Returns the beam to aim at inside the gap. `centre` gives the middle of the gap. `farthest` gives the deepest beam: every beam within `tol` of the deepest range counts as equally deep, and the middle one of those is taken.
- Why: a plain `argmax` on an open straight (all beams at max_range) returns the first one, which is the right edge of the gap, so the car would hug the right wall. Taking the middle of the deepest beams avoids that.
- Tests (28 Nov, workspace): 9 cases: centre, single peak, flat plateau gives the middle, plateau within tol, deeper beams outside the gap ignored, one-beam gap, gap at the edges, bad mode / out-of-range gap raises ValueError. Pipeline test: box ahead gives an aim more than 10° from straight ahead.

### F5 `steer_from_index(i, angle_min, inc, max_steer) -> float`
- Steering angle (rad) = the angle of aim beam `i` in the original scan (`angle_min + i * inc`), clamped to ±`max_steer`. Left is +, the ROS convention for both the beam and the steering angle.
- Why: steering equal to the beam angle is the standard F1TENTH Follow-the-Gap law. It is simple and its sign can be checked in shadow mode. The clamp keeps the real car inside its ±0.10 rad limit; the sim file can use a wider limit. Assumes the laser is mounted facing forward (yaw 0); a yawed mount must add its offset.
- Tests (1 Dec, workspace): 9 cases: straight = 0, ±5° not clamped, both ends clamped, exactly at the limit, wider sim limit, `max_steer` ≤ 0 raises. Pipeline test: box ahead and wall on the right give full left (+0.10).

### F6 `speed_rule(steer, closest, v_min, v_max, stop_dist, slow_dist, max_steer) -> float`
- Returns the forward speed. It is 0 when the closest obstacle is nearer than `stop_dist` (or unknown or blocked). Otherwise it is the smaller of two caps: a turn cap (v_max straight, falling to v_min at full steering) and a distance cap (v_min at `stop_dist`, rising to v_max at `slow_dist`).
- Why: the real car can only steer ±0.10 rad, so when it wants a sharp turn it must slow down to make it. A close obstacle needs time to steer away. Taking the smaller cap means either reason alone is enough to slow down. `slow_dist` and `max_steer` were added to the planned signature so both ramps are parameters, not hidden constants.
- Tests (1 Dec, workspace): 11 cases: straight and far gives v_max, full steering either side gives v_min, half steering is halfway, steering beyond the limit is capped, close obstacle slows, smaller cap wins, inside stop_dist stops, NaN / 0 / negative closest stops, inf closest counts as far, never above v_max, bad parameters raise.

### `ftg_step(ranges, angle_min, inc, p: FtgParams) -> FtgResult` (part of N1)
- Runs one scan through F1 to F6 and returns steering, speed, aim beam, gap (in original scan indices) and the closest range ahead. With no usable beam or no free gap, it returns speed 0 and steering 0. All node logic lives here, so it can be tested without ROS.
- **Closest in the car's path.** Speed uses the forward distance to the nearest point inside the car's straight path (|y| ≤ `path_half_width` = 0.20 m). The first version (decision 002) used every beam within ±20°; in corners that cone saw the side wall and stopped the car for good (sim run 1). Replaced on 1 Dec (decision 003).
- Default aim is `centre` since 1 Dec: `farthest` stalled at every start in the offline laps (decision 003).
- Tests (1 Dec, workspace): 10 cases: straight corridor gives straight at full speed, box beside steers away and keeps moving, box ahead with wall right gives full left and slower, wall close ahead stops, box close ahead stops, all NaN stops, empty scan stops, no free gap stops, gap/aim in original indices, steering never above the limit.

### F1b `fill_short_unknown(r, max_run) -> r` (added 6 Dec, P3, decision 008)
- Runs of at most `max_run` blocked/unknown beams (0) with a valid beam on both sides take the **nearer** of the two neighbour ranges. Longer runs and runs at the array edge stay 0 (blocked). `max_run` 0 = off. Called in the pipeline right after F1.
- **Why the nearer neighbour, not interpolation or "free":** it can only shrink free space, so an unseen wall is never turned into a gap (decision 001 option 4 and decision 006 still hold); one silent beam no longer splits the forward gap (review W1).
- Tests (6 Dec, workspace): single gap, run = max, run > max stays, edge run stays, off at 0, never above either neighbour (500 random beams, 20 % unknown), input not modified.

### F5b `steer_to_target(angle, dist, p) -> float` (added 6 Dec, P2, decision 008)
- `steer_mode: angle`: the beam angle (the old F5 behaviour). `steer_mode: pursuit`: rear-axle pure pursuit to the aim point d = min(dist, `pursuit_max_dist`) along the beam, laser `lidar_x` ahead of the rear axle: δ = atan(2·L·y / (x² + y²)). Clamped to ±`max_steer`.
- **Why pursuit on the car:** the beam angle is the direction of the point, not the wheel angle that reaches it; a point 3 m away at 10° needs 0.030 rad, not 0.175 rad (review W5). With the car's 0.15–0.35 s steering delay the 6× too large command would weave. Same law as the team's gap mode (`pursuit_steer`).
- Tests (6 Dec, workspace): 3 m at 10° = 0.0301 rad, angle mode = beam angle, sign and limit, distance cap, unknown mode raises.

### `_plan(...)` + `ftg_desired(angles, ranges, p) -> (steer | None, info)` (added 6 Dec, P1, decision 008)
- `_plan` runs F1, F1b, the in-path closest, F2b, F2, F3, F4 once; `ftg_step` (sim node) and `ftg_desired` (team driver) both use it, so the car and the sim share one pipeline. In `steer_mode: angle` `ftg_step` is exactly the 1 Dec code path.
- `ftg_desired` is the contract of the team's `reactive_driver` `gap_desired(a, r, p)`: beam angles + ranges (invalid = inf), returns the steering and `info` (`reason`, `aim_deg`, `gap_deg`, `closest_m`) or `(None, {"reason": "NO_GAP"})`. No speed: on the car the team driver owns speed, AUTO gating, ramp and the swept-path check (SPRINT Phase 2c).
- Tests (6 Dec, workspace): same steer as `ftg_step` (car and sim params), no gap → None, all unknown → None, box ahead → steers away, empty / one-beam input → None; review lane table 1.1 / 2.2 / 2.6 m × 0–4 silent beams → |steer| < 0.05 rad and moving (was −0.292 / +0.315); 20-beam dropout ahead stays blocked.

### P4 `unknown_ahead_slow` in `_plan` / `ftg_step` (added 9 Dec, review W2)
- `_plan` also returns `unknown_ahead`: a beam with no usable range (after the short-run fill) inside the cone the car's path covers at the stop distance, |angle| ≤ atan(`path_half_width` / `stop_dist`) (car 21.8°, sim 26.6°). With `unknown_ahead_slow: true` (car) `ftg_step` caps the speed at `v_min`; sim `false` (unchanged).
- **Why:** with no-return = blocked (decision 006) silent beams drop out of the in-path distance, so a run of them straight ahead read as "10 m clear" and allowed `v_max` (review W2). Crawling is the safe answer when the path cannot be seen; stopping would stall the car in the corridor (front ±20° only 23 % valid).
- Only the sim / shadow node uses it: on the car the team driver owns speed (`ftg_desired` has no speed; its steering is unchanged by this flag — tested).
- Tests (9 Dec, workspace): 20 silent beams ahead → speed = v_min; clear lane keeps speed; 3 silent beams (filled) not slowed; silence at 40–50° not slowed; flag off → unchanged; `ftg_desired` identical with the flag on or off; YAML car true / sim false.

## On the car (P5, 7 Dec): `reactive_driver.py mode:=ftg`
- The team driver (`EngZaq/f1tenth_uj` `tools/real_car_tests/reactive_driver.py`) gets a third mode `ftg`; `decide()` calls `ftg_core.ftg_desired(a, r, ftg_params(p))` from a **byte-identical vendored copy** of `tools/behavior/ftg_core.py` (`FTG_CORE_SOURCE` names the sim commit). Everything after the desired steering is the team's code: rate limit, swept-path selection, per-side clamps, AUTO gating, 0.5 m/s² ramp, latch, status. `NO_GAP` latches like gap mode. Default `mode` stays `wall`.
- Driver parameters `ftg_*` (car values): fov 180°, max range 10 m, smooth 5, fill 6 beams, car radius 0.25 m, min free 1.0 m, disparity 0.3 / 0.25 m, pursuit max 1.2 m; fixed: unknown = blocked, centre aim, pursuit with the guard's `LIDAR_X_M` / `WHEELBASE_M`, `max_steer` = larger side (the driver clamps per side).
- Why a mode, not our own node: the supervisor already arms this driver; gating, ramp, guard pre-check and status come for free (decision 008).
- Patch `sprint/patches/2026-12-07-car-reactive-driver-ftg-mode.patch` on `moatasem/real-car-tests` @ `61bdfa1` (branch `ahmad/ftg-mode`), for Moatasem / Zaid.
- **Contract test (P7b)** `tests/behavior/test_car_contract.py` with `F1TENTH_CAR_REPO=<car clone>`: vendored copy byte-identical; driver names its source and accepts `ftg`; 1.1 m corridor with 0 / 1 / 3 silent beams → |steer| < 0.03, `GUARD_PASS`, no stop; wall 0.9 m ahead latches; no speed outside AUTO. Skipped (not failed) without the variable or on a car branch without mode ftg.

## Node (N1): `tools/behavior/ftg_node.py`
```
/scan (LaserScan) ──► ftg ──► drive_topic (AckermannDriveStamped)   sim /drive · car /drive_shadow → later /drive_auto
                         └──► /ftg/markers (MarkerArray)            green sphere = aim, blue cubes = gap ends
```
- Converts messages only; the logic is `ftg_step`. Safety: if no scan arrives for `scan_timeout` (0.25 s), it publishes speed 0; on Ctrl-C it publishes speed 0 for 0.3 s (6 messages) before shutting down. History: run 1 showed rclpy's default Ctrl-C handler shut ROS down before the stop was sent (fixed 1 Dec); run 3 showed a single stop published right before shutdown was still lost and the Gym kept the last command into a wall (fixed 2 Dec).
- Every `FtgParams` field is a ROS parameter and can be changed live (`ros2 param set /ftg v_max 1.5`). Invalid values (v_min > v_max, stop_dist ≥ slow_dist, unknown aim_mode) are rejected.
- Checked in the workspace against stand-in ROS classes (1 Dec): corridor with a box 1.5 m ahead gives steer +0.079 rad, speed 0.61 m/s, 3 markers; a 1 s scan gap gives speed 0; a bad parameter is rejected and a good one accepted. **Not yet run under real ROS.**

### Parameters: sim vs car
| Parameter | Sim (`ftg_sim.yaml`) | Car (`ftg_car.yaml`) | Why |
|---|---|---|---|
| drive_topic | `/drive` | `/drive_shadow` | car: shadow only; live on the car = team `reactive_driver mode:=ftg` calling `ftg_desired` (Phase 2c); never `/drive` |
| max_steer | 0.4189 rad (sim limit) | 0.315 rad (decision 004) | smaller measured lock; the team driver applies its own per-side caps 0.349 / 0.315 |
| v_min / v_max | 0.5 / 1.0 m/s | 0.4 / 0.8 m/s | first car runs slower; raise after a full pass |
| stop_dist | 0.4 m | 0.5 m | more margin for real braking |
| car_radius | 0.25 m | 0.25 m | half-width 0.155 + margin |
| no_return_free | `true` (inf = free, decision 001) | `false` (inf = blocked, decision 006) | LakiBeam returns nothing on ~18 % of front beams even near walls |
| fill_unknown_max | 0 (off) | 6 beams (PROPOSED, tune on bags P9) | Gym LiDAR has no dropouts; LakiBeam does (review W1, decision 008) |
| steer_mode | `angle` | `pursuit` | keeps sim runs R1–R4b unchanged; car needs the wheel angle (review W5, decision 008) |
| lidar_x / wheelbase | 0.0 / 0.33 m | 0.215 / 0.26 m | pursuit only; car values from the team's `physical_path_guard.py` |
| pursuit_max_dist | 1.2 m | 1.2 m | as the team's gap mode (1.5 × lookahead 0.8) |
| others | same | same | fov 180°, max_range 10, smooth 5, min_free 1.0, centre aim, path_half_width 0.20, disparity 0.3 / 0.25 m |

Car assumptions to check (S0.2, S0.4): scan topic `/scan`; LiDAR mounted facing forward (yaw 0); steering limit still 0.10 rad.

## Test evidence
| Date | Where | Functions | Result |
|---|---|---|---|
| 28 Nov | Ahmad's laptop | F1–F3 | `24 passed in 0.18s` |
| 1 Dec | Ahmad's laptop | F1–F4 | `33 passed` |
| 1 Dec | Ahmad's laptop | F1–F5 | `42 passed in 0.14s` |
| 1 Dec | Ahmad's laptop | F1–F6 | reported done (output not pasted) |
| 1 Dec | Ahmad's laptop | F1–F6 + ftg_step | `63 passed in 0.15s` |
| 1 Dec | Gym sim run 1 | node, 0.10 rad, farthest | ✘ stopped 0.09 m from a wall after ~3 s (node ~30 Hz, ~0.9 ms/scan) |
| 1 Dec | offline laps | decision 003 version | lap 4/4 starts for max_steer ≥ 0.15 rad; stall at 0.10 (`results/ftg-offline-laps.md`) |
| 1 Dec | workspace | F1–F6, F2b, ftg_step | `71 passed` |
| 1 Dec | Ahmad's laptop | + YAML tests | `74 passed`, commit `31c1088` |
| 1 Dec | Gym sim run 3, no boxes | decision 003 version | ✔ 9 laps of 39.7 s, never stopped, closest wall 0.41 m, 0 contacts while driving; car hit wall after Ctrl-C (stop lost, fixed) — `results/ftg-sim-run3.md` |
| 3 Dec | workspace | decision 006 (no-return rule + smoothing) | `157 passed`; dropout scene: old rule −0.315 rad into the unseen wall, new rule straight; offline laps unchanged at 0.4189 (4/4, 40.0–40.1 s); car settings 0.315 rad / 0.3 m/s: 4/4 no crash, no stall (0.69 laps when the 80 s harness limit ends the run) |
| 2 Dec | Gym sim run 4, 3 boxes | same | ✔ 20.48 laps of 40.7 s, 0 contacts, closest 0.24 m, steering up to −0.397 rad; watchdog + Ctrl-C stop worked — `results/ftg-sim-run4-boxes.md` |

| 6 Dec | workspace (cloud, clean clone of `86b2c4b`) | F1b, F5b, `_plan`, `ftg_desired`, YAMLs | `256 passed, 15 subtests passed` (232 old + 24 new); offline laps at 0.4189 unchanged: 4/4, 40.0–40.1 s before and after; inside the team `reactive_driver` (`28d1db1`) with the car YAML: 1.1 m corridor with 0 / 1 / 3 silent beams → steer 0.000, GUARD_PASS; oval R 1.2 both ways at 0.3 / 0.7 / 1.0 m/s, steering 0.15 s late → full lap, no stop, max offset 0.167–0.175 m (team wall mode 0.053–0.060 m) |
| 6 Dec | Ahmad's laptop | same | `256 passed in 0.98s`; groups Fill 7 · Pursuit 5 · Lane/Desired 9 · CarYaml 3; offline laps 4/4, 40.0 / 40.0 / 40.1 / 40.1 s; Gym with 3 boxes ~175 s (~4 laps), never stopped (speed 0.61–0.97 m/s), closest ahead in path 0.85 m, callback ≤ 2.03 ms, Ctrl-C stop ✔; commit `b7a5792` pushed |

| 7 Dec | workspace (cloud), car branch `ahmad/ftg-mode` @ `61bdfa1` | P5 mode ftg, P7b | team `reactive_driver.py --self-test` PASS, old rows identical; ftg rows: straight 0 / 1 / 3 silent beams +0.000, corner R 1.2 entry ±0.160, wall 0.9 m ahead DEAD_END latched, laps both ways at 0.3 / 0.5 / 0.7 / 1.0 m/s with steering 0.15 s late max offset 0.167–0.175 m; `auto_supervisor` and `driver_replay_grid` self-tests PASS; our suite `262 passed, 18 subtests` with `F1TENTH_CAR_REPO`, `256 passed, 6 skipped` without; contract test fails when the copy changes by one byte, skips on `61bdfa1` |
| 8 Dec | Ahmad's laptop, car copy `~/f1tenth_uj_car` = `742792c` + car patch v2 (`ed70bf5`) | P5, P7b, P4 | team self-tests: `PASS reactive_driver`, `PASS auto_supervisor`, `PASS driver_replay_grid`; ftg rows identical to the cloud (0 / 1 / 3 silent +0.000, corner ±0.160, wall 0.9 m DEAD_END latched, laps 0.3–1.0 m/s max offset 0.167–0.175 m); our suite `271 passed, 7 skipped` without and `278 passed` with `F1TENTH_CAR_REPO` (contract 7 passed); offline laps first line `LAP t 40.0` (rest not pasted); pushed `dcabb95` |
| 9 Dec | workspace (cloud) | P4 `unknown_ahead_slow`; car patch v2 on `742792c` | `271 passed, 7 skipped` (278 passed with `F1TENTH_CAR_REPO`); offline laps 4/4, 40.0 / 40.0 / 40.1 / 40.1 s (unchanged); car `--self-test`, `auto_supervisor`, `driver_replay_grid` PASS with the new copy; contract test failed on the old copy as designed, then passed |

- Car-copy loop (P12, 9 Dec, workspace, team `Driver` `mode ftg` + team mux guard, measured brakes): 23 m loop, lane 1.1 m, R 0.80 m bend: **8 / 8 laps, no stop, no contact** at 0.3 / 0.5 / 0.7 / 1.0 m/s with 0.15 and 0.35 s steering delay; wall clearance 0.124–0.156 m at 0.3–0.7 (wall driver 0.055–0.079 m, and it stopped at 0.7 / 1.0 with 0.35 s delay). Sudden centred box: stops in 1.1 / 1.6 m lanes up to 0.7 m/s, swerves in a 2.2 m lane; **hits the box at 1.0 m/s in the 1.6 m lane** (as does the wall driver) → boxes only up to 0.7 m/s (`results/car-copy-loop.md`).

## Known limits (so far)
- A car radius set too small lets the car aim at gaps it cannot pass. On the car, the radius must include a safety margin (car width 0.31 m means 0.155 m half-width, plus margin).
- FTG aims at the middle of the widest gap, so in bends it runs ~0.17 m off the lane centre (team wall following ~0.06 m, 6 Dec contract check). Fine as the fallback; the bag replay (P9) compares them on real scans.
- Long dropouts (more than `fill_unknown_max` beams, e.g. the corridor with 23 % valid front beams) stay blocked and can still close the gap; decide after P9 (P3b).
- Many dropouts (NaN, and inf on the car) shrink gaps, because they count as blocked. In a wide hall, far walls out of LakiBeam range may close every gap, so the car stops. Check on real bags `174200` and `171417` (D1).
