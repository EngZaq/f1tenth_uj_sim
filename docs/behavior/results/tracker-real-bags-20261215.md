Report: Ch. 4 · Req: M2 (tasks 2.1–2.3)

# Tracker and moving layer on the 15 Dec car bags (16 Dec)

Data: the five FTG runs of 15 Dec afternoon (`final_1215.tar`): 170328, 171550, 173700 (earlier track layouts), 180411 (full test, final track, no boxes) and 181248 (final track, box ladder: the car stopped after each lap and a box was placed by hand). Analysis offline, read-only: the car's own detector settings (`max_detect_range` 4.0 m, silent neighbours = cannot tell), `tracker_core` + `motion_core.MovingLayer` with the car defaults, on every scan.

Pose: 180411 and 181248 localised on `map_20261215` by point-to-plane ICP against a reference cloud built from 180411 at `build_map.sh`'s poses, odometry as the guess (scan-to-scan jitter p50 0.5 mm, p95 3.4 mm; 181248: 93 % of the points within 5 cm of the reference). The earlier layouts do not match the final map, so all five runs were also run in the odometry frame without the map filter (the harder case: every false wall box goes to the tracker).

Pass criteria (set before the run): while the car drives, no track gets a moving class and no YIELD / TRAIL; still boxes read below 0.10 m/s (median).

## Result

| Run | Driving scans | Scans with a box | Moving-class scans while driving, before → after F30 | YIELD / TRAIL while driving, before → after |
|---|---|---|---|---|
| 170328 (odom) | 6876 | 26 % | 145 (11 tracks) → **0** | – |
| 171550 (odom) | 1712 | 57 % | 78 (5 tracks) → **0** | – |
| 173700 (odom) | 1329 | 31 % | 19 (1 track) → **0** | – |
| 180411 (map) | 1516 | 0 % (the hose walls make no boxes) | 0 → 0 | 0 → 0 |
| 181248 (map) | 3160 | 38 % (9.5 % removed by the map filter) | 74 (3 tracks, odom) → **0** | 2 YIELD (1.5 s, 0.9 s) + 2 TRAIL → **0** |

Still boxes on 181248 (map frame, tracks ≥ 1 s): speed median 0.002–0.02 m/s, but up to 0.30 m/s at single moments as the car passes them. They drifted at most 0.27 m (p99 0.27 m) over any window from 0.5 s to 4 s.

Why the still boxes read as moving: the LiDAR sees only the faces of the box turned to the car. As the car passes, a different face is seen, so the detected centre slides 0.1–0.3 m. The Kalman filter turns that slide into up to 0.3 m/s. Without a fix the car would have stopped twice (YIELD) and slowed twice (TRAIL) on the box-ladder run for boxes that never moved.

Fix (F30, `motion_core.DisplacementGate`): a track gets a moving class only if it also moved at least 0.35 m within 3 s (or since it was first tracked). Margin over the worst still-box drift: 0.08 m.

The moving events that remain on 181248 all fall in the stopped periods (STOP / AUTO_READY), when a person carried a box onto the track: 13 tracks, 14 events. Those objects did move, so the tracker was right.

## Cost of the gate (sim closed loop, `moving_box_run.py`, stadium, 0.5 m/s)

| Case | Before F30 | After F30 |
|---|---|---|
| no box | DONE 23.8 s | DONE 23.8 s |
| box ahead, same way, 0.25 m/s | DONE 47.1 s (TRAIL) | DONE 50.9 s (TRAIL only in short spells; the sim detector also loses this box for seconds in the bends) |
| box crossing at 0.3 m/s | YIELD, then FOLLOW, 27.1 s | YIELD 7.0–7.7 s, then the same short AVOID as without the layer, 27.2 s |
| oncoming 0.2 m/s | guard stop (latched) | guard stop (latched) |

No contact in any case. Car self-test (`behavior_driver.py --self-test`): a box crossing 2.5 m ahead at 0.4 m/s gets YIELD from 2.95 s (was 2.40 s), before it reaches the car's width at 3.30 s. Speed is 0 throughout, and FOLLOW resumes at 5.45 s.

Accepted trade-off: an object slower than about 0.12 m/s counts as still (the planner goes around it or stops, as for a box), and a moving object is called moving 0.35 m after it is first tracked: 0.9 s at 0.4 m/s, 1.4 s at 0.25 m/s. Until then the planner treats it as a still box, which is the safe default. False stops on still boxes cost every lap; a slow box handled as still costs only the avoid.

## Limits of this evidence

- None of these bags contains a box moving while the car drives. The real speed of a string-pulled box, and how fast it is called moving, come from today's G7 recording.
- One run on the final track had boxes (181248, 5 placements). The 0.27 m drift limit should be re-checked on the 17 Dec runs.

Unit tests: `test_motion_core.py` 30 passed (new: still box sliding ±0.12 m at up to 0.38 m/s is never moving; a crossing at 0.4 m/s is called moving within 1.3 s; gate window and forget; parameters refused). Behaviour suite with the car repo: 446 passed, 2 failed (the known ftg_core copy check, which needs `ahmad/ftg-deep-aim`).
