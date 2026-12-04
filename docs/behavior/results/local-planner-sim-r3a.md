Report: Ch. 4 · Req: F3, F4

# Local planner in the Gym with 3 boxes (R3a), 3 Dec 2026

Setup: `scripts/run_sim_boxes.zsh` (3 boxes, side 0.25 m), `obstacle_detector_node` (sim YAML), `local_planner_node` (sim YAML: 0.4189 rad, wheelbase 0.33, 1.0 / 0.6 m/s). Bag `results/2026-12-03_lp_sim_r3a` (Ahmad's laptop).
Pass criteria (set before): ≥ 3 laps, 0 contacts, AVOID at each box and back to FOLLOW, STOP < 2 s in total.

## Run 1 (before fix 4, no bag summary)
- At the box at s ≈ 1 m: offset +0.30 → +0.45 m chosen, but the car stayed at d ≈ +0.06 for 3 s → STOP BLOCKED. Cause: each re-plan restarted the shift flat (decision 007, fix 4).

## Run 2 (with fix 4), bag summary
| Metric | Value |
|---|---|
| duration | 266.4 s, scans 30.0 Hz |
| laps | **4.76**, lap times 45.3 / 46.8 / 46.8 / 47.3 s |
| contacts (body box) | **0** |
| closest wall | 0.189 m; 5th percentile 0.284 m |
| steering | −0.252 … +0.164 rad |
| stopped | **45.9 s (17.2 %)** ✘ (all at the end) |

- Boxes at s ≈ 7–9 and 24–26: AVOID with offset −0.30 / −0.15 m; the car reached d = −0.29 / −0.21 (fix 4 works), then back to FOLLOW.
- Box at s ≈ 1 m, lap 5: `n_obs` went 1 → 0 for ~1.5 s in the corner (detector lost the box), the planner returned to the line, and the box reappeared 0.6 m ahead → STOP BLOCKED until Ctrl-C.

Closest approach (summary CSV): 0.19 m from the LiDAR to box 2 at t = 34 s and 128 s (every lap): about 3–4 cm body clearance, not the planned 10 cm → fix 6 (detected boxes inflated by 0.07 m). At the final stop the nearest object was 0.39 m away (stopped, no contact).

Result: 3 of 4 criteria ✔; the STOP criterion ✘. Cause: detector flicker → fix 5 (2 s obstacle memory, decision 007). Offline with a flaky detector: 0 contacts, 0 blocked on 8/8 starts. **Gym rerun pending.** In the full stack, a long block would also hand over to Follow-the-Gap after 3 s (behaviour state machine).
