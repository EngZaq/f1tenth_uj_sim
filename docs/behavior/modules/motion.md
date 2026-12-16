Report: 3.7.4 · Req: M2 (moving objects), tasks 2.2, 2.3

# Moving objects: class, prediction, TRAIL / YIELD

Code: `tools/behavior/motion_core.py` (NumPy, no ROS) · tests `tests/behavior/test_motion_core.py` (26) · uses `tracker_core.py` ([tracker.md](tracker.md)) · stage: workspace ✔, sim ✔ ([results](../results/moving-box-sim-20261216.md)), bag –, car –

Input once per new scan: the planner's boxes of that scan (map frame, after the map filter), the car's (s, d) on the race path, the path. Output: an action NONE / TRAIL / YIELD, a speed limit for the planner, a reason, the classified tracks.

| Function | What it does | Why this way |
|---|---|---|
| F24 `frenet_velocity(path, x, y, vx, vy)` | track velocity → (vs along the path, vd across it) at the track's own s | the class must not depend on where the track is on the map; along / across the path is what matters for the car |
| F25 `classify(vs, vd, std_vel, p)` | UNSURE if the velocity 1-sigma > 0.10 m/s; STATIC below 0.10 m/s; CROSSING if \|vd\| ≥ \|vs\|; else SAME (vs > 0) or ONCOMING | a fresh track has a large velocity uncertainty: it stays UNSURE instead of being called moving on one noisy step |
| F26 `ClassVote` | a new class must hold 0.2 s before it is reported; `forget` drops dead track ids | no flicker between STATIC and SAME for a box pulled slowly |
| F27 `predict_sd(path, x, y, vx, vy)` | constant-velocity positions 0–1.5 s ahead every 0.1 s, in (s, d) | 1.5 s covers the car's stop from 0.7 m/s (0.43 m at 1.0 m/s) with room |
| F28 `corridor_window(t, s_obj, d_obj, s_car, d_car, half_width, s_ahead_max)` | which predicted points are inside the car's corridor (d ± 0.40 m) and within 3 m ahead of the car front | car half 0.155 + box half 0.125 + 0.12 margin |
| F29 `MovingParams`, `MovingLayer.step` | YIELD: a CROSSING / ONCOMING track whose prediction enters the corridor → speed 0, held until 0.5 s after the conflict is gone. TRAIL: a SAME track in the corridor ahead → `v = max(0, vs + 0.8 (gap − (1.0 + 1.0 vs)))`. `moving_xy()` = positions the planner ignores (0.35 m) | stop for a crosser rather than swerve around a box that will not be there; the trail gap stays above the mux's 0.8 m check, so the guard never latches behind a slow box |

Test evidence: `test_motion_core.py` 26 passed (params refused out of range; Frenet velocity on a circle; each class incl. UNSURE and the 45° edge; vote hold and forget; prediction on a straight and a bend; corridor edges; layer: far object ignored, crossing → YIELD then NONE after `clear_s`, same-way → TRAIL with the gap law, moving off by default). Tracker 25 passed.

## On the car (behavior_driver.py, 16 Dec)

The node takes the layer with `-p moving:=true` (default false; everything else unchanged when off).

| Parameter | Sim | Car default | Meaning |
|---|---|---|---|
| `moving` | on in the moving runs | **false** | the layer at all |
| `moving_corridor_half_m` | 0.40 | 0.40 | corridor half-width around the car's d |
| `moving_gap_min_m` | 1.0 | 1.0 (≥ 0.8 refused below) | car front → object while trailing |
| `moving_time_gap_s` | 1.0 | 1.0 | extra gap per m/s of object speed |
| `moving_clear_s` | 0.5 | 0.5 (≤ 1.0) | wait after a YIELD before driving on |

Car self-test (`behavior_driver.py --self-test`, synthetic LakiBeam scans): a box crossing a 2.2 m lane 2.5 m ahead at 0.4 m/s → YIELD from 2.40 s (box 0.24 m outside the corridor) to 5.40 s, speed 0 throughout, FOLLOW again at 5.45 s; the planner never swerved for it.

Known limit: a new moving box is a still box for the planner for its first 0.5–1 s (3 hits to confirm + 0.2 s class hold + speed above 0.10 m/s), so the car may stop briefly before it trails or yields.
