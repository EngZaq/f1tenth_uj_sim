Report: Ch. 4 · Req: F3, F4

# Follow-the-Gap in the Gym simulator: run 4, three boxes (2 Dec 2026)

**Setup.** `scripts/run_sim_boxes.zsh` (default boxes: 25 cm squares at s = 8, 17, 26 m along the centerline, d = +0.35, −0.35, +0.30 m). Node `ftg_node.py` with `config/behavior/ftg_sim.yaml` (same as run 3). Bag `results/2026-12-02_ftg_sim_run4_boxes`; summary `results/2026-12-02_ftg_sim_run4_boxes_summary.csv` by `tools/behavior/ftg_bag_summary.py`.

**Pass criteria (set before the run):** ≥ 5 laps, 0 contacts, no long stop; car stays still after the node is stopped.

## Results
| Metric | Value |
|---|---|
| Bag duration | 834.3 s (25 029 scans at 30.0 Hz) |
| Laps | **20.48**, every lap 40.7–40.8 s (run 3 without boxes: 39.7 s) |
| Contacts (scan point inside the body box) | **0** |
| Closest wall or box | 0.239 m (1st percentile 0.265 m) |
| Speed | mean 0.86 m/s, max 1.00; stopped 0.0 s |
| Steering used | −0.397 … +0.253 rad (sim limit 0.4189) |
| Callback time | ~0.55 ms mean, < 1.6 ms max (node log) |
| Shutdown | simulator closed first → node logged `no scan -> publishing speed 0` (watchdog); then Ctrl-C → `stopped: published speed 0 for 0.3 s`, no traceback |

**Verdict: pass** (R1 part 2). R1 complete.

## Steering demand (input for S0.4, the real wheel limit)
| \|steer\| above | share of time |
|---|---|
| 0.10 rad | 57.1 % |
| 0.15 rad | 18.2 % |
| 0.20 rad | 6.4 % |
| 0.25 rad | 2.4 % |
| 0.30 rad | 1.4 % (71 short episodes in 20.5 laps, at two places on the track) |
| 0.35 rad | 0.4 % |

With boxes, Follow-the-Gap briefly needs up to about 0.40 rad at two places. Without boxes it needed at most 0.244 rad (run 3). If the real car reaches less, those places need a lower speed or a wider spot for the boxes; this is to be checked against the turning-circle measurement.
