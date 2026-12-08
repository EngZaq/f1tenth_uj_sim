Report: 3.7.2 · Req: S3

# 009 — Obstacle detector on the car: silent neighbours mean "cannot tell", not open space

Date: 9 Dec 2026 · Same idea as decision 006 (FTG: no return = blocked) applied to the detector. Sim unchanged.

## Context
- The detector reports a cluster as a box only if the nearest valid beam on each side is at least `occlusion_margin` away in depth. When only beams without a return were found within `neighbour_search` (5) beams, it used +inf: "open space behind".
- The LakiBeam returns nothing on many beams that hit a wall (team `LIDAR_SETTINGS_REVIEW_2026-12-04.md`: front ±20° 76 % valid in the hall, 23 % in the corridor). External review W6 (5 Dec): patchy walls give false boxes.
- Reproduced 9 Dec: a flat wall 1.5 m ahead with 10 silent / 10 valid beams gives at least one false box with the sim rule.

## Options
1. Keep the rule; raise `min_points` or `occlusion_margin` — does not remove the cause, and also hides real boxes.
2. Search further for a valid neighbour — a long silent run still ends in +inf.
3. **Silent-only neighbours = cannot tell (`None`), car only** — the cluster is not reported.

## Decision
Option 3, parameter `no_return_is_open`: `true` in the sim, `false` on the car.

## Why
- A false box makes the planner swerve or stop on an empty lane; a box missed only when there is nothing measurable behind it on both sides is rare on the track (boxes stand in front of walls).
- Same reasoning and same parameter style as decision 006, so the car rules stay consistent.

## Consequences
- On the car a box in open space with no echo behind it is not reported; FTG and the team's swept-path check (mux) still stop the car for anything in the path.
- To check on real bags (D3): false boxes per scan on runs without boxes = 0; boxes found when placed.

## Evidence
`tests/behavior/test_detector_car_mode.py` (9 Dec): patchy wall 1.0 / 1.5 / 2.5 / 3.5 m × patterns 10/10, 6/12, 20/8 → 0 boxes (car); ≥ 1 with the sim rule; real boxes still found (in front of a wall, 0.3 m left, with 3 silent beams beside it).
