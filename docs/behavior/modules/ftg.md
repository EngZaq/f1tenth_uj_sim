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
| drive_topic | `/drive` | `/drive_shadow` | car: shadow first; `/drive_auto` only behind drive_gate (S0.3); never `/drive` |
| max_steer | 0.4189 rad (sim limit) | 0.10 rad until S0.4 | 0.10 cannot lap the sim track; car value from the turning-circle test (decision 003) |
| v_min / v_max | 0.5 / 1.0 m/s | 0.4 / 0.8 m/s | first car runs slower; raise after a full pass |
| stop_dist | 0.4 m | 0.5 m | more margin for real braking |
| car_radius | 0.25 m | 0.25 m | half-width 0.155 + margin |
| no_return_free | `true` (inf = free, decision 001) | `false` (inf = blocked, decision 006) | LakiBeam returns nothing on ~18 % of front beams even near walls |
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

## Known limits (so far)
- A car radius set too small lets the car aim at gaps it cannot pass. On the car, the radius must include a safety margin (car width 0.31 m means 0.155 m half-width, plus margin).
- Many dropouts (NaN, and inf on the car) shrink gaps, because they count as blocked. In a wide hall, far walls out of LakiBeam range may close every gap, so the car stops. Check on real bags `174200` and `171417` (D1).
