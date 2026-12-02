Report: 3.7.4 · Req: F4

# Local planner (M5): go around a box and come back to the racing line

Purpose: keep the car on the team's global route and leave it only where a box is in the way. Candidate paths are sideways offsets d(s) from the route (Frenet frame, `frenet_core.py`): shift to the free side, pass the box, shift back. Paths the car cannot steer, or that hit a box or leave the track, are rejected; the cheapest remaining one goes to Pure Pursuit as `/local_path`.
Code: `tools/behavior/local_planner_core.py` (NumPy, no ROS) · tests: `tests/behavior/test_local_planner_core.py`
Stage status: F10 ✔ workspace · F11–F15 – · node (N3) – · sim – · car –

## Functions

### F10 `quintic_offset(d0, d1, L, s) -> (d, d', d'')` and `min_shift_length(delta_d, kappa_max)`
- Smooth sideways shift from d0 (at s = 0) to d1 (at s = L): d = d0 + Δd·(10u³ − 15u⁴ + 6u⁵), u = s/L. Slope and second derivative are zero at both ends. Before 0 it holds d0, after L it holds d1. Also returns d′ and d″ for the feasibility check.
- `min_shift_length`: on a straight, the path curvature ≈ d″, which peaks at 5.7735·|Δd|/L². So a shift is steerable if L ≥ √(5.7735·|Δd| / κ_max), with κ_max = tan(δ_max)/0.33.
- Why a quintic: a straight-line or cubic shift has a jump in curvature at its ends, i.e. an instant steering jump the servo cannot follow. The quintic is the lowest-order polynomial that starts and ends with zero slope and zero curvature.
- Numbers for the car: δ_max 0.10 rad → κ_max 0.303 1/m → a 0.5 m shift needs L ≥ 3.09 m. δ_max 0.30 rad → κ_max 0.94 1/m → L ≥ 1.75 m. The S0.4 measurement decides which.
- Tests (3 Dec, workspace): 12 cases: end points, zero slope and curvature at both ends, midpoint halfway with peak slope 15/8·Δd/L, monotonic without overshoot, holds outside [0, L], derivatives match numeric ones, peak d″ formula, no-shift case, L ≤ 0 raises; `min_shift_length` gives 3.09 m for the sprint example, the shift at that length stays within κ_max, κ ≤ 0 raises.
