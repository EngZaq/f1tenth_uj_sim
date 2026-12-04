Report: Ch. 4 · Req: F3, F4, S2

# Full stack in the Gym with 3 boxes (R4), 4 Dec 2026

Setup: simulator with 3 boxes, `obstacle_detector_node`, `local_planner_node` → `/planner/drive`, `ftg_node` → `/ftg/drive`, `behavior_node` → `/drive` (all sim YAMLs; local planner with memory 2 s and inflation 0.07 m). Bag `results/2026-12-04_stack_sim_r4` (Ahmad's laptop).
Pass criteria (set before): ≥ 3 laps, 0 contacts, closest ≥ 0.25 m, FOLLOW → AVOID → FOLLOW at each box; fault A (planner killed → FALLBACK, Follow-the-Gap drives on); fault B (detector killed → STOP, then FALLBACK after 3 s).

## Bag summary
| Metric | Value | Pass |
|---|---|---|
| duration | 270.3 s, scans 30.0 Hz | |
| laps | **4.99**, lap times 54.6 / 55.8 / 51.5 / 53.0 s | ✔ |
| contacts (body box) | **0** | ✔ |
| closest | 0.226 m (scan min); 5th percentile 0.267 m | ✘ (0.25) |
| steering | −0.353 … +0.169 rad | |
| stopped | 33.6 s (12.4 %) | ✘ |

## State machine (behaviour node log)
- FOLLOW → AVOID → RETURN → FOLLOW around the box at s ≈ 24 m, every lap.
- At the boxes at s ≈ 0.5 m and ≈ 9.7 m: AVOID → STOP (no free path) → after 3 s FALLBACK (blocked too long) → Follow-the-Gap drives past → FOLLOW/RETURN (pose back) within 1–2 s. Seen 9 times; **the car always got going again and never touched anything.**
- **Fault B ✔:** detector stopped at t ≈ 800 s → planner `STOP NO_OBSTACLE_MSG` → behaviour `AVOID -> STOP`, then `STOP -> FALLBACK (blocked too long)` after 3.0 s → Follow-the-Gap drove on.
- **Fault A: not run** (the detector was stopped instead). Repeat next run.

## Cause of the stops (planner log)
- Box at s ≈ 0.5 m: offset +0.30 planned for 4 s, but the car's d rose only 0.01 → 0.07 (hard right corner) → +0.45 / +0.60 too late → BLOCKED.
- Box at s ≈ 9.7 m: car reached d = −0.30, then drifted to −0.20 while −0.30 was planned → inside the margin → BLOCKED.
- Both: re-planning from the car each cycle, while the car lags its path → **fix 7 (stitching), decision 007.** Gym rerun pending.
