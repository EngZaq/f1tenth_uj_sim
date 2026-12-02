Report: 3.7.4 · Req: F4

# Local planner (M5): go around a box and come back to the racing line

Purpose: keep the car on the team's global route and leave it only where a box is in the way. Candidate paths are sideways offsets d(s) from the route (Frenet frame, `frenet_core.py`): shift to the free side, pass the box, shift back. Paths the car cannot steer, or that hit a box or leave the track, are rejected; the cheapest remaining one goes to Pure Pursuit as `/local_path`.
Code: `tools/behavior/local_planner_core.py` (NumPy, no ROS) · tests: `tests/behavior/test_local_planner_core.py`
Stage status: F10 ✔ (laptop 117, `3358ad7`) · F11 ✔ (124, `aba2445`) · F12 ✔ (132, `284ded0`) · F13 ✔ (140, `b119276`) · F14–F15 ✔ workspace · node (N3) – · sim – · car –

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
