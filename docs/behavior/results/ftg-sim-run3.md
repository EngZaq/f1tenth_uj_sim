Report: Ch. 4 · Req: F3, S2

# Follow-the-Gap in the Gym simulator: run 3, no boxes (1 Dec 2026)

**Setup.** Gym simulator (`scripts/run_sim.zsh`), team track `uj_technical_loop_v1`, no boxes. Node `tools/behavior/ftg_node.py` with `config/behavior/ftg_sim.yaml` (centre aim, disparity extender, in-path speed check, max_steer 0.4189 rad, speed 0.5–1.0 m/s). Bag `results/2026-12-01_ftg_sim_run3` (/scan, /drive, /ftg/markers, /tf). Summary by `tools/behavior/ftg_bag_summary.py` (CSV `results/2026-12-01_ftg_sim_run3_summary.csv`).

**Pass criteria (set before the run):** ≥ 3 full laps, no contact, not stopped for long.

## Results
| Metric | Value |
|---|---|
| Bag duration | 368.9 s (11 067 scans at 30.0 Hz, 10 558 drive commands) |
| Node driving | 0 – 351.9 s (Ctrl-C at 351.9 s) |
| Laps | **9.00**: 8 laps of 39.7 s each, last lap 40.8 s |
| Speed | mean 0.87 m/s, max 1.00 m/s; stopped 0.0 s |
| Steering used | −0.196 … +0.244 rad (limit 0.4189) |
| Closest wall **while the node was driving** | **0.414 m**; 0 contact scans |
| Callback time | about 1.0–1.3 ms mean, < 3 ms max (node log) |
| Offline model (`ftg-offline-laps.md`), same settings | 40.0 s per lap; Gym 39.7 s |

**Verdict: pass** for laps without boxes (R1 part 1).

## Failure found: car kept driving after Ctrl-C
After the node was stopped at 351.9 s, no stop command reached the simulator. The Gym kept the last command (0.83 m/s, −0.14 rad), and the car hit the wall 3.8 s later (contact from 355.7 s to the end of the bag; 303 scans).
- Cause: the node published its stop message and shut down immediately; the message was lost.
- Fix (2 Dec): on Ctrl-C the node publishes speed 0 six times over 0.3 s before shutting down.
- Lesson for the car: software can die without sending a stop. The car side must never keep using an old command. `drive_gate` (S0.3) only forwards commands younger than 0.2 s, and the deadman must be held.

## Sim vs offline
Lap time 39.7 s in the Gym vs 40.0 s offline; the closest wall 0.41 m in the Gym. The offline kinematic model predicted the Gym result well for this track and speed.
