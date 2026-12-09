Report: 3.7.4 · Req: F4

# Local planner (M5): go around a box and come back to the racing line

Purpose: keep the car on the team's global route and leave it only where a box is in the way. Candidate paths are sideways offsets d(s) from the route (Frenet frame, `frenet_core.py`): shift to the free side, pass the box, shift back. Paths the car cannot steer, or that hit a box or leave the track, are rejected; the cheapest remaining one goes to Pure Pursuit as `/local_path`.
Code: `tools/behavior/local_planner_core.py` (NumPy, no ROS) · tests: `tests/behavior/test_local_planner_core.py`
Stage status: F10 ✔ (laptop 117, `3358ad7`) · F11 ✔ (124, `aba2445`) · F12 ✔ (132, `284ded0`) · F13 ✔ (140, `b119276`) · F14–F15 ✔ workspace · node (N3) ✔ workspace (decision 007) · sim – · car –

## Functions

### F10 `quintic_offset(d0, d1, L, s) -> (d, d', d'')` and `min_shift_length(delta_d, kappa_max)`
- Smooth sideways shift from d0 (at s = 0) to d1 (at s = L): d = d0 + Δd·(10u³ − 15u⁴ + 6u⁵), u = s/L. Slope and second derivative are zero at both ends. Before 0 it holds d0, after L it holds d1. Also returns d′ and d″ for the feasibility check.
- `min_shift_length`: on a straight, the path curvature ≈ d″, which peaks at 5.7735·|Δd|/L². So a shift is steerable if L ≥ √(5.7735·|Δd| / κ_max), with κ_max = tan(δ_max)/0.33.
- Why a quintic: a straight-line or cubic shift has a jump in curvature at its ends, i.e. an instant steering jump the servo cannot follow. The quintic is the lowest-order polynomial that starts and ends with zero slope and zero curvature.
- Numbers for the car: δ_max 0.10 rad → κ_max 0.303 1/m → a 0.5 m shift needs L ≥ 3.09 m. δ_max 0.30 rad → κ_max 0.94 1/m → L ≥ 1.75 m. The S0.4 measurement decides which.
- Tests (3 Dec, workspace): 12 cases: end points, zero slope and curvature at both ends, midpoint halfway with peak slope 15/8·Δd/L, monotonic without overshoot, holds outside [0, L], derivatives match numeric ones, peak d″ formula, no-shift case, L ≤ 0 raises; `min_shift_length` gives 3.09 m for the sprint example, the shift at that length stays within κ_max, κ ≤ 0 raises.

### F11 `make_candidates(path, s0, d0, offsets, L, hold, ds=0.1, L_back=None) -> dict`
- One candidate per target offset, measured from the car at s0 (current offset d0): quintic shift d0 → target over L, hold the target for `hold` metres (to pass the box), quintic shift back to d = 0 over `L_back` (default L). Sampled every ds; returns s, d, d′, d″ and world x, y (via `sd_to_xy`). Target 0 is the "stay on / return to the line" candidate.
- Why this shape: shift, hold and return are all quintic or constant, so d, d′ and d″ are continuous at every join, and the steering never jumps. A fixed set of offsets (a "fan") is cheap to check and easy to explain; the car picks one each cycle.
- Tests (3 Dec, workspace): 7 cases: array shapes and sampling (7 m at 0.1 m → 71 points), shift/hold/return profile values, world points on a straight (y = d), zero candidate stays on the line, continuity of d, d′, d″ at the joins (ds = 0.01 m), on the real closed route across the start line every world point has exactly its planned offset (error < 10⁻⁶ m), bad arguments raise.
- Figure: `docs/behavior/figures/candidates_s30.png`. Nine candidates (−0.6 … +0.6 m) at s0 = 30 m on the team route, shift 2 m, hold 1 m, crossing the start line. Made with `tools/behavior/plot_candidates.py`.

### F12 `path_curvature(x, y)`, `feasible(cands, kappa_max, margin=0)`, `kappa_max_from_steer(delta_max)`
- `path_curvature`: signed curvature (+ = left) of each candidate from its world points, κ = (x′y″ − y′x″)/(x′² + y′²)^1.5 with index derivatives, so the point spacing does not matter. `feasible`: a candidate is kept if its largest |κ| ≤ κ_max·(1 − margin); κ_max = tan(δ_max)/0.33.
- Why from world points: the real path curvature is the route's own curvature combined with the shift. Checking d″ alone (F10) is only correct on a straight; in a corner a shift towards the inside sharpens the turn.
- Tests (3 Dec, workspace): 8 cases: κ_max for 0.10 rad = 0.3040 1/m and bad angles raise, circle r = 2 m gives ±0.5 1/m with the right sign, straight gives 0 for uneven spacing, < 3 points raises, a shift at the minimum length is feasible and at 0.7× is not, a bigger offset needs more curvature, margin works.
- **Finding (3 Dec):** the team route itself (`uj_technical_slam_01_registered.csv`) peaks at **0.88 1/m** measured from its points (the file's `kappa` column says up to 1.08). Following it exactly needs δ ≈ atan(0.33·0.88) = **0.28 rad** (0.34 rad with the file value). At 0.10 rad not even the racing line is steerable at s = 30 m (test). At s0 = 30 m with 2 m shifts: sim limit 0.4189 rad keeps targets −0.30 … +0.30 m; 0.30 rad keeps only d = 0. Longer shifts for larger offsets will be needed (F15). The real wheel angle (S0.4) decides what is possible on the car.

### F13 `relevant_obstacles(s, d, r, max_abs_d)` and `collides(cands, obs_x, obs_y, obs_r, half_width=0.155, margin=0.10)`
- `relevant_obstacles`: keeps only obstacles with |d| ≤ `max_abs_d` (on the track). The N2 sim check saw two single wall pieces at d = −0.78 and −0.63 m; they must not make the car swerve.
- `collides`: the car is a disc of its half-width (0.155 m) moving along the candidate. A candidate hits if any point comes within obstacle radius + half-width + margin of an obstacle centre. Distances are in world coordinates, so they are exact in corners too. Also returns each candidate's **clearance** (smallest free distance between car edge and obstacle edge), which the cost (F14) uses to prefer paths with more room.
- Why a disc and a margin: a disc is the simplest exact check for a car of 0.31 m width whose heading follows the path. The 0.10 m margin covers detector error (up to 0.12 m in s, 0.10 m in d in the N2 check) and Pure Pursuit tracking error.
- "Seen in ≥ 2 messages before avoiding" is a time filter; it belongs in the node (N3), not in this per-scan function.
- Tests (3 Dec, workspace): 8 cases: box on the line blocks only the centre candidate (clearance of the left candidate = 0.5 − 0.125 − 0.155 m), box on the left blocks centre and left, margin changes the verdict, no obstacles → nothing hits (clearance ∞), several obstacles → the closest counts, boxes behind or far ahead ignored, on the curved team route a box 0.4 m left blocks +0.5 but not −0.5, wall pieces from the N2 check are dropped.

### F14 `cost(offsets, last_offset, clearance, w_offset=1.0, w_change=0.5, w_clear=0.5, clear_ref=0.4)`
- Cost = w_offset·|target| (stay near the racing line) + w_change·|target − last target| (no zig-zag between cycles) + w_clear·max(0, 0.4 − clearance)/0.4 (prefer room around the box). No obstacle → no clearance penalty.
- Why these three terms: the racing line is the fastest path (team global planner), so leaving it costs; switching sides every scan would make the steering oscillate; and the margin in F13 is a hard limit, while more room than that is still better.
- Tests (3 Dec, workspace): no obstacle prefers the line, previous side preferred, more room cheaper.

### F15 `select(ok, hit, cost)` and `plan(path, s0, d0, last_offset, obs_s, obs_d, obs_r, params) -> PlanResult`
- `select`: cheapest candidate that is feasible and collision-free, or None.
- `plan`: one full cycle. For every shift length (2, 3, 4 m) × target offset (−0.6 … +0.6 m in 0.15 m steps): candidates (F11) → feasibility with 5 % steering reserve (F12) → keep on-track obstacles (F13a) → collision and clearance (F13b) → cost (F14, + 0.05 per metre of shift length so the quicker shift wins a tie) → select (F15a). Returns the chosen offset, shift length and path (world x, y and Frenet s, d), or index −1 when nothing is possible (later: STOP or the Follow-the-Gap fallback).
- Why several shift lengths: F12 showed short shifts are not steerable in corners; a longer one is (s0 = 30 m chose L = 3 m).
- Tests (3 Dec, workspace): 7 cases on the team route: free track stays on d = 0 at four places; box on the line 3 m ahead → offset ≥ 0.3 m with ≥ 0.10 m clearance at four places (chosen ±0.45 m); box on the left → goes right; wall piece at d = −0.78 ignored; boxes across the whole track → none; max_steer 0.10 rad at s = 30 m → none (not even the line is steerable); chosen path starts at the car.

### F15 changes (3 Dec, decision 007): `PlannerParams.wheelbase`, `horizon`, `beside`
- `wheelbase` (sim 0.33, car 0.26) is used for κ_max, the same value as the follower.
- **Hold past the box:** the offset is held until `hold` m past the furthest box within `horizon` (6 m). With a fixed 1 m hold, a box 5 m ahead made every candidate collide, and the car stopped for good.
- **Margin per box:** for a box beside the car (centre ≤ `beside` = 0.5 m ahead of the rear axle) that the car is already sideways clear of, the margin is lowered to the current sideways gap. A box behind the rear axle gets no margin. Boxes ahead keep the full 0.10 m. `collides()` now takes one margin per obstacle.
- Tests (3 Dec, workspace): box 5–5.5 m ahead at car limits is not blocked (4 places); hold reaches 0.5 m past the box; beside the box with 0.05 m sideways gap → accepted, keeps the gap, never touches; box behind → stays on the line; box 0.8 m ahead keeps the full margin; wheelbase 0.26 keeps more candidates than 0.33.

## Path following (N3): `tools/behavior/follow_core.py` — decision 007

### F17 `pure_pursuit(x, y, yaw, path_x, path_y, lookahead, wheelbase, max_steer) -> (steer, i)`
- Target = the first path point at or after the nearest one that is ≥ lookahead away (else the last point); steer = atan(wheelbase·2·y_c / l_d²), clamped.
- Why: the team's Pure Pursuit reads a fixed file, but our path changes every cycle. Same algorithm and lookahead (0.8 m) as the team's.
- Tests (3 Dec, workspace): 13 cases: straight, sign left/right, exact formula, circle gives atan(L/R), heading used, clamp, points behind skipped, short path, empty, bad parameters; closed loop from 0.4 m off reaches < 3 cm within 4 m; follows a 0.45 m avoidance shift with < 0.10 m error; car values (0.26 m, 0.315 rad) hold a 2 m circle within 5 cm.

### F18 `confirm_obstacles(prev_x, prev_y, cur_x, cur_y, tol)` and F19 `speed_command(v_path, v_max, avoiding, v_avoid)`
- F18 keeps only obstacles seen in two messages in a row (within 0.3 m), so a single stray detection never makes the car swerve. F19: speed = min(route speed, v_max), and ≤ v_avoid while off the line.
- Tests (3 Dec, workspace): 7 cases.

### Node `tools/behavior/local_planner_node.py`
```
TF map <- base_frame ──┐
/obstacles ────────────┼─► local_planner ──► drive_topic (sim /drive, car /drive_shadow)
                       │                └──► /local_path, /local_planner/status ("FOLLOW|AVOID|STOP ...")
```
- Speed 0 when the pose is older than 0.25 s, when the detector has been silent for 0.5 s, or when the planner says blocked; speed 0 for 0.3 s on Ctrl-C.

| Parameter | Sim (`local_planner_sim.yaml`) | Car (`local_planner_car.yaml`) |
|---|---|---|
| base_frame | `ego_racecar/base_link` | `base_link` (rear axle) |
| drive_topic | `/drive` | `/drive_shadow` |
| wheelbase / max_steer | 0.33 / 0.4189 | 0.26 / 0.315 |
| v_max / v_avoid | 1.0 / 0.6 | 0.3 / 0.3 |
| path_file | team sim route | **sim route until the team has a car route (S0.5)** |

### Evidence (3 Dec)
| Where | What | Result |
|---|---|---|
| workspace | all behaviour tests | `187 passed` |
| offline loop (`lp_offline_run.py`) | sim limits, 3 boxes, 4 starts | 4/4 laps, 0 contacts, 0 blocked |
| offline loop | **car limits** (0.315 rad, 0.26 m, 0.3 m/s) | **4/4 laps, 0 contacts, 0 blocked**, box corner ≥ 0.051 m |
| node + stand-in ROS | sim YAML | 1.18 laps / 55 s, 0 contacts; stale pose → STOP; silent detector → STOP |

### F10/F15 change (3 Dec, Gym run R3a): the shift continues across re-plans
- `quintic_offset(d0, d1, L, s, slope0=0)` now also matches the start slope d′(0) = `slope0` (d″(0) = 0, end conditions unchanged). `make_candidates(..., slope0)`, `plan(..., slope0)`, and `frenet_slope(path, s0, yaw)` = tan(yaw − route heading), clipped to ±1.
- Why: with a flat start at every 20 Hz re-plan, the target slid ahead with the car, which never reached the offset (Gym: d stayed at +0.06 while +0.45 was chosen, then STOP BLOCKED before the box).
- Tests (3 Dec, workspace): all six boundary conditions, slope 0 = the old shift, derivatives match numeric ones, `frenet_slope` values and clip, a re-planned shift reaches > 0.40 of 0.45 m by 4 m, and the flat restart falls short (documents the bug). `222 passed`. Offline loop after the fix: sim and car limits each 4/4 laps, 0 contacts, 0 blocked.

## N3c (9 Dec, S7): the planner as a car driver — `tools/behavior/planner_driver_core.py`
Req: N3c · Car contract: one driver object per tick, one command for the mux AUTO input, like the team's `pure_pursuit_driver`.
- `PlanDriverParams` — car values: speed 0.3, `v_avoid` 0.3, lane half 0.55 m, wall margin 0.05 m, half-width 0.155, box margin 0.10, inflate 0.07, confirm 0.3 m, memory 2 s, stitch 0.20 m, steer 0.315, wheelbase 0.26, laser 0.215 m, detector car rules (`no_return_is_open: false`, 4 m), `latch_blocked` (True alone, False inside the behaviour driver). `max_offset` = lane half − half-width − wall margin (1.1 m lane → 0.345 m).
- `planner_params(p)` — `PlannerParams` with the offsets limited to the lane (1.1 m → −0.3…+0.3). **Why:** the planner does not see walls; in the 1.1 m lane an offset of 0.45 m would put the car side on the wall.
- `scan_boxes_to_map(scan, pose, p)` — detector → map frame with the rear-axle pose **at the scan stamp** (+ `inflate`). **Why not the pose now:** at 0.7 m/s a 50 ms old scan places a box 3.5 cm wrong (tested: exactly 0.035 m).
- `PlanDriver.step(scan, pose_at_scan, pose, v_meas, now, mux_mode, ...)` — boxes (confirm 2 scans, memory) → Frenet → `plan()` (stitching as N3) → the **team's** `Tracker` on the chosen local path (its lookahead law, ramp, pose / XTE checks) → the **team's** `reactive_driver.select` (the mux's own `swept_path_guard`: keep, shift or DEAD_END). BLOCKED / DEAD_END latch speed 0 until the mux leaves AUTO_ACTIVE. The team code is passed in (no import of the car repo).
- Tests (9 Dec, workspace) `tests/behavior/test_planner_driver_core.py`: **12 passed, 2 skipped** (14 with `F1TENTH_CAR_REPO`): offsets per lane; car values; box ahead → map (±0.15 m along, ±0.05 m across); rotated pose (box 2 m ahead at 90°); pose-at-scan shift 0.035 m; no boxes; clear lane → FOLLOW, offset 0, `GUARD_PASS`, speed 0.5, local path handed to the tracker; centred box in the 1.1 m lane → first scan FOLLOW (not confirmed), second BLOCKED + latch, latch holds on a clear scan, cleared by re-arm; box in a 2.2 m lane → AVOID, |offset| ≥ 0.45, `v_avoid`; DEAD_END latches; not AUTO → speed 0; no pose / no scan → not published. Team code: 2.2 m lane, box seen from 5 m → passed, box gap > 0.1 m; 1.1 m lane → BLOCKED stop.
- Found while testing: with nothing measured behind a box (open space beyond it) the car detector reports no box (decision 009 rule); a back wall makes it visible again.
- Car-copy results (team Tracker + select + mux guard, measured brakes): `results/car-copy-loop.md` part 3.
