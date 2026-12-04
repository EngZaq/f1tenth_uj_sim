Report: Ch. 4 · Req: F3, F4

# Follow-the-Gap at the CAR limits with 3 boxes (R1b), 4 Dec 2026

Question: run 4 (2 Dec) passed the 3 boxes but used up to 0.397 rad of steering; the real car has 0.315 rad (decision 004) and an AUTO speed cap of 0.3 m/s. Does Follow-the-Gap still get round?
Setup: `scripts/run_sim_boxes.zsh` (3 boxes, side 0.25 m); `ftg_node` with `ftg_sim.yaml` plus `max_steer 0.315, v_min 0.2, v_max 0.3, stop_dist 0.5, no_return_free false` (the car rule, decision 006). Bag `results/2026-12-04_ftg_sim_r1b` (Ahmad's laptop).
Pass criteria (set before): ≥ 1.5 laps, 0 contacts, steering within ±0.315 rad, stopped ≈ 0 s.

| Metric | Value | Pass |
|---|---|---|
| duration | 412.4 s, scans 30.0 Hz, drive msgs 12373 | |
| laps | **3.15**, lap times 131.0 / 131.1 / 131.1 s | ✔ |
| contacts (body box) | **0** | ✔ |
| steering | −0.315 … +0.236 rad (limit reached only briefly at boxes) | ✔ |
| speed | mean 0.26 m/s, max 0.30 | |
| stopped | **0.0 s** | ✔ |
| closest | 0.238 m (scan min); 5th percentile 0.378 m | |

Result: **pass.** With the car's steering and speed, and missing returns counted as blocked, Follow-the-Gap laps the box course without contact or stopping. Lap times are identical to 0.1 s (deterministic sim). A 20-min unrecorded run before this one (same settings) also never stopped.
Limits: Gym car wheelbase 0.33 m (real 0.26 m, which turns tighter, so this is conservative); perfect LiDAR (no dropouts); boxes only, no moving objects.
