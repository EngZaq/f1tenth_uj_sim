# Full stack in the Gym with stitching + fault A (R4b)

Report: Ch. 4 · Req: F3, F4, S2

**Date:** 4 Dec 2026, 21:31–21:40 (Amman time) · **Bag:** `results/2026-12-04_stack_sim_r4b` · **Summary CSV:** `results/2026-12-04_stack_sim_r4b_summary.csv`

## Setup
- **Map:** `uj_technical_loop_v1_boxes` (centreline 35.3 m), boxes from `sim_boxes.yaml`.
- **Nodes:** `obstacle_detector`, `local_planner` → `/planner/drive`, `ftg` → `/ftg/drive`, `behavior` → `/drive`. One behaviour node was running (re-run after an earlier attempt that had two).
- **Parameters:** `local_planner_sim.yaml` (wheelbase 0.33, max steer 0.4189 rad, v 1.0 m/s, v 0.6 m/s while avoiding, obstacle memory 2.0 s, inflation 0.07 m, stitch tolerance 0.20 m), `behavior_sim.yaml`, `ftg_sim.yaml`.
- **Fault A:** Ctrl-C on the local planner at bag t ≈ 512.5 s. Expected result: behaviour switches to FALLBACK (Follow-the-Gap).

## Pass criteria (written before the run)

| # | Criterion | Result | |
|---|---|---|---|
| 1 | ≥ 3 laps | 13.95 laps: about 12.4 on the planner, then about 1.6 on Follow-the-Gap after fault A | ✔ |
| 2 | 0 contacts | 0 scans | ✔ |
| 3 | closest ≥ 0.25 m | **0.245 m** (scan min) | ✘ by 5 mm (see below) |
| 4 | < 5 s stopped | 0.6 s (0.1 %) | ✔ |
| 5 | Fault A → FALLBACK | planner stopped at 373.46 → `FOLLOW -> FALLBACK (pose lost)` at 373.80 (0.34 s); Follow-the-Gap drove 64 s with no stop | ✔ |

## Numbers
- **Duration:** 576.7 s; 17,305 scans (30.0 Hz); 11,537 drive messages.
- **Lap times on the planner:** 41.1–41.3 s for 12 laps (spread 0.2 s). The partial lap on Follow-the-Gap took 43.7 s.
- **Speed:** mean 0.83 m/s, max 1.00 m/s.

| Phase | Time | Closest | 5th percentile | Scans < 0.25 m | Steering range |
|---|---|---|---|---|---|
| Planner | 512 s | 0.247 m at t = 35.4 s (AVOID, 0.6 m/s, s ≈ 24.9, offset −0.15) | 0.288 m | 1 of ~15,400 | −0.253..+0.173 rad |
| Follow-the-Gap (after fault A) | 64 s | 0.245 m at t = 543.2 s (0.71 m/s, steer −0.24) | 0.384 m | 3 | −0.397..+0.236 rad |

- **Behaviour state machine:** every box went FOLLOW → AVOID → RETURN → FOLLOW. There were no BLOCKED or STOP states.
- **Planner:** the fewest free candidates was 4 (box at s ≈ 7–8, offset −0.30).
- **Timing:** detector callback mean 0.6–0.9 ms; Follow-the-Gap callback mean 0.9–1.2 ms.

## Criterion 3 miss
The closest distance went under 0.25 m on 4 single scans:
- **1 in the planner phase:** 3 mm under, on the side of the box at s ≈ 25, which the planner passes with its smallest offset (−0.15 m).
- **3 in the Follow-the-Gap phase:** up to 5 mm under.

Contacts stayed at 0.

The miss was recorded, not passed by changing the criterion after the run. No parameter was changed.

## Decision (5 Dec)
Ahmad accepted the miss as a recorded deviation, so the R3 and R4 sim stages are closed. If tuning is needed later, the first knob is the planner's smallest offset (0.15 → 0.20 m), followed by a full re-run with the same criteria.

## Sim vs car
These are sim parameters (1.0 m/s, wheelbase 0.33). The car uses 0.3 m/s, wheelbase 0.26, ±0.315 rad and `/drive_shadow`, so these clearances do not carry over. They must be measured again on the car.
