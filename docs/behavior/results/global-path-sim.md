Report: Ch. 4 · Req: F4

# Global path node + Frenet: boxes in (s, d), Gym simulator (2 Dec 2026)

**Setup.** `scripts/run_sim_boxes.zsh` (default boxes, 25 cm, placed by (s, d) along `maps/uj_technical_loop_v1_centerline.csv`: s = 8, 17, 26 m; d = +0.35, −0.35, +0.30 m). Obstacle detector with `obstacle_detector_sim.yaml`. `global_path_node.py` with `path_file` = the same centerline (so placed and measured (s, d) use the same reference). Follow-the-Gap drove the car past the boxes for about 3 laps. Log every 30 detector messages (~1 s).

**Pass criteria (set before the run):** each box reported within |Δs| ≤ 0.2 m and |Δd| ≤ 0.10 m of its placed (s, d).

## Results (49 log lines, ~3 laps)
| Box placed at | Reported s | Reported d | Max error |
|---|---|---|---|
| s = 8.00, d = +0.35 | 7.92 – 8.01 | +0.31 … +0.41 (most +0.35) | Δs 0.08, Δd 0.06 |
| s = 17.00, d = −0.35 | 16.88 – 17.01 | −0.25 … −0.36 | Δs 0.12, Δd 0.10 |
| s = 26.00, d = +0.30 | 25.95 – 26.01 | +0.24 … +0.30 | Δs 0.05, Δd 0.06 |

**Verdict: pass.** The detector → TF (laser → map) → Frenet chain puts each box within 12 cm along and 10 cm across the route. The largest errors are the first and last readings of each pass, when only an edge of the box is visible.

**False detections:** 2 single-message detections, `s=23.73 d=−0.78` and `s=18.19 d=−0.63`. Both lie outside the track (half-width 0.54–0.76 m), so they are wall pieces. Consequence for the local planner (F13): ignore obstacles with |d| beyond the track half-width at that s, and require an obstacle to be seen in more than one message before avoiding it.
