Report: 3.7.4 · Req: F3, F4

# Follow-the-Gap (M3): the map-free fallback planner

Purpose: steer into the largest free gap in the LiDAR scan. No map or localization needed, so the car can always fall back to it.
Code: `tools/behavior/ftg_core.py` (NumPy, no ROS) · tests: `tests/behavior/test_ftg_core.py`
Stage status: sim – · bag – · shadow – · car –

Pipeline per scan: `preprocess` → `apply_bubble` → `max_gap` → `aim_index` → `steer_from_index` → `speed_rule`.

## Functions

### F1 `preprocess(ranges, angle_min, inc, fov_deg, max_range, smooth_n=1) -> (r, i0)`
- Keeps only the beams within ±fov/2 of straight ahead. Bad beams are fixed: NaN or ≤ 0 becomes 0 (blocked), +inf becomes `max_range` (free). Values are clipped, then smoothed with a moving average. `i0` maps a kept beam back to its angle.
- Why: a NaN is an unknown range, so it is treated as blocked (safe), while inf means "no return within range", so it is treated as free (decision 001). Smoothing is a convolution, not a loop.
- Tests (28 Nov, workspace): 10 cases: FOV crop and i0 angle, bad beams, all inf, all NaN, empty scan, inc = 0, FOV outside the scan, one beam, even window, spike averaged, input not modified.

### F2 `apply_bubble(r, inc, car_radius) -> r`
- Finds the closest beam with range > 0 and zeros every beam within ±ceil(atan(car_radius / d) / inc) of it. Returns a new array.
- Why: an angular half-width atan(R/d) covers the car's width at the obstacle's distance, so the bubble shrinks with distance. A fixed beam count would be too wide far away and too narrow close up.
- Tests (28 Nov, workspace): 7 cases: width = formula (46 beams for R = 0.2 m at 1 m), farther gives a smaller bubble, existing zeros ignored, closest beam at the array edge, very close obstacle blocks all, all-zero or empty input, input not modified.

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

## Test evidence
| Date | Where | Functions | Result |
|---|---|---|---|
| 28 Nov | Ahmad's laptop | F1–F3 | `24 passed in 0.18s` |
| 1 Dec | Ahmad's laptop | F1–F4 | `33 passed` |
| 1 Dec | Ahmad's laptop | F1–F5 | `42 passed in 0.14s` |
| 1 Dec | workspace | F1–F6 | `53 passed` |

## Known limits (so far)
- A car radius set too small lets the car aim at gaps it cannot pass. On the car, the radius must include a safety margin (car width 0.31 m means 0.155 m half-width, plus margin).
- Many NaN dropouts (dark or shiny surfaces) can shrink gaps, because NaN counts as blocked. Check this on the real bag.
