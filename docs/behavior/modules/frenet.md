Report: 3.7.4 · Req: F4

# Frenet frame (M4): s along the route, d sideways

Purpose: describe the car and the boxes as (s, d) relative to the team's global route: s = metres along the route, d = metres to the side (+ = left of the driving direction). Avoidance then becomes simple: keep s moving, change d for a while, come back to d = 0.
Code: `tools/behavior/frenet_core.py` (NumPy, no ROS) · tests: `tests/behavior/test_frenet_core.py`
Stage status: unit tests ✔ (laptop 102 passed, commit `79bf54e`) · node (N2) sim check ✔ 2 Dec (`results/global-path-sim.md`: boxes within 0.12 m in s, 0.10 m in d) · car – (needs localization on the car, S0.5)

Route used: `reference/generated/uj_technical_slam_01_registered.csv` (team, same file as Pure Pursuit): 344 points, 0.1 m apart, closed loop, 34.375 m, clockwise (total turning −2π), speed 0.91–1.20 m/s, tightest curvature 1.08 1/m (radius 0.92 m).

## Functions

### F7 `load_path(csv_file, speed_csv=None) -> Path`
- Reads the team route format (`s;x;y;psi;kappa;vx;ax`, speed = vx) or a centerline CSV (`x_m,y_m,...`, no speed). An optional team speed profile (`planned_speed_mps`) replaces the speed and must have one row per point. Closed if the last point is within two spacings of the first.
- Why: the same file Pure Pursuit follows, so local plans are offsets from exactly the line the car already drives.
- Tests (2 Dec, workspace): team route (344 points, closed, 34.375 m, s increasing, speed range), speed profile replaces speed, wrong-length profile raises, centerline CSV, missing file raises, open/closed detection.

### F8 `xy_to_sd(path, x, y) -> (s, d)` and F9 `sd_to_xy(path, s, d) -> (x, y)`
- `sd_to_xy`: point = c(s) + d·n(s), where c(s) is linear between route points and the heading (so the normal n) is interpolated **smoothly** along s.
- `xy_to_sd`: start from the nearest segment projection, then Newton steps until (p − c(s)) is perpendicular to the route direction; d = the sideways component. Scalars or arrays; s wraps on a closed loop and is clipped on an open path.
- Why the smooth heading: with plain segment normals, every point on the outside of a corner projects onto the same corner point, and the round trip fails by several cm (about 2.7 cm at d = 0.5 m on this route). With a smoothly turning normal the round trip is exact while |d| < local corner radius (0.92 m here; we use ±0.6 m).
- Tests (2 Dec, workspace): straight (left positive, right negative, sd→xy, clipped ends, arrays), circle (inside = left for counter-clockwise, s wraps, round trip across the start line), team route (every waypoint d = 0, **round trip of 2000 random points with |d| ≤ 0.6 m: max error 4·10⁻¹² mm**, requirement < 1 cm; a point 0.4 m left is 0.4 m from the centre point).

Helpers for the node: `transform_2d` (child-frame point → parent frame from a 2D TF) and `yaw_from_quaternion`; 3 tests.

Evidence: laptop `python3 -m pytest -q tests/behavior` → 102 passed (2 Dec, commit `79bf54e`); workspace with helpers → 105 passed.

### F7c `load_path` reads the team's race path (added 9 Dec, S5)
- A CSV with header `x,y,yaw,s,curvature` (team `race_path.py`, `EngZaq/f1tenth_uj` `tools/real_car_tests/`) loads as a **closed** path (the first point is not repeated, so closure is not guessed from the end gap), speed = none (the planner then uses its `v_max`). Missing columns or non-finite x / y → `ValueError`. Old formats unchanged.
- **Why:** on the car the global path is the team's file (`final/path/path_20261205.csv`, 23.0 m, 5 cm spacing, clean-map frame). Reading it directly keeps one path for the team's pure pursuit and our planner; we do not build our own route tool.
- Tests (9 Dec, workspace, `tests/behavior/test_frenet_team_path.py`): stadium written exactly like the team's writer → closed, length within 1 cm, heading vs the team `yaw` < 0.03 rad, Frenet round trip < 1 cm; closed even with a 1.5 m end gap; missing column / NaN rejected; old formats still load. With `F1TENTH_CAR_REPO`: the team's real `build_path` on our sim lap → team header, loads closed, length within 3 % of the lap, every lap point within 0.35 m of the path.

### N2c `tools/behavior/make_team_format_path.py` (added 9 Dec, S5)
- Imports the team's `build_path` (smoothing spline, push away from walls, curvature check) from the car-repo clone, gives it our sim lap + the sim map (PNG, read here with the team's thresholds because the team `GridMap` reads PGM only) and writes `reference/generated/sim_race_path.csv` exactly like the team's writer. Nothing in the car repo is changed.
- Result on `uj_technical_loop_v1` (car repo `742792c`, wheelbase 0.33): 699 points, 34.936 m, feasible, κ max 0.704 left / 0.586 right (limits 0.937 / 0.839), clearance min 0.483 m, max 0.112 m off the lap.
- Line endings: the team's writer (Python `csv.writer`) ends lines with `\r\n`; `git am` stores the committed copy with `\n`. Same numbers (`diff --strip-trailing-cr` → SAME on the laptop, 9 Dec); the loader reads both.
- Offline planner loop (`lp_offline_run.py`, new `route_file` option, 3 boxes, 4 starts): hand route 4/4 laps, 0 contacts, min clearance 0.065–0.067 m; **team-format path 4/4 laps, 0 contacts, min clearance 0.151–0.160 m**, steering ≤ 0.206 rad; same path at car limits (0.315 rad, wheelbase 0.26, 0.7 / 0.5 m/s): 4/4, 0 contacts, min clearance 0.150–0.155 m.

Evidence 9 Dec laptop: `279 passed, 10 skipped` / `289 passed` with `F1TENTH_CAR_REPO`; tool on the laptop makes the same path (SAME ignoring line endings); offline planner identical to the cloud (4/4, 0 contacts, 0.151–0.160 m); Gym lap on the team-format path ✔ (`results/global-path-team-format-sim.md`); pushed `0cd57ff`.

## Node (N2): `tools/behavior/global_path_node.py`
```
route CSV ──► global_path ──► /global_path (nav_msgs/Path, map, latched; pose.z = speed)
/obstacles (detector, laser frame) ──TF──► (s, d) ──► /obstacles_sd (text labels "s=.. d=..") + log
```
- Parameters: `path_file` (default team route), `speed_file` (optional), `frame_id` (map), `obstacles_topic`, `log_every`.
- Sim check (planned): with `path_file` = the sim centerline, the three sim boxes (placed at s = 8, 17, 26 m; d = +0.35, −0.35, +0.30 m along that centerline) must be reported within |Δs| ≤ 0.2 m and |Δd| ≤ 0.10 m. (The detector reports the centre of the visible face, so s may read up to ~0.13 m short.)

## Known limits
- Valid for |d| < local corner radius (0.92 m); beyond that a point can be closer to another part of the loop. Boxes on this track are within ±0.6 m.
- `xy_to_sd` picks the nearest segment first; where two parts of the track come close (< 1 m apart), a far-off point could snap to the wrong part. Not the case on this route.
