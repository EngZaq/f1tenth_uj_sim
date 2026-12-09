Report: Ch. 4 · Req: P12, S6

# Car-copy loop: laps and sudden boxes with the team's driver and mux guard (9 Dec 2026, workspace)

Code under test: the team's `reactive_driver.Driver` (modes `wall` and `ftg`, car branch `ahmad/ftg-mode`, `FTG_CORE_SOURCE` sha256 `6660e0a76930`) and the team's mux check (`swept_path_guard` default travel 0.8 m + `auto_path_gate`), run in `car_copy_core.py` (module doc `modules/car_copy.md`, brake model decision 010).
Setup for every row: scan 30 Hz, driver and mux 20 Hz, silent beams 2 % run starts (mean 4 beams), mux `auto_low_visibility_test` ON (as on 5 Dec; with it OFF the mux refused at the first tick with `SWEEP_UNKNOWN_CORRIDOR_TOO_WIDE`, every mode), driver defaults except `mode` and `speed_mps`.
Clearance = gap between the car body incl. wheels (0.31 m wide) and the nearest wall / box; `inf` = farther than ~0.85 m.
Raw output: `car-copy-2026-12-09/laps_{wall,ftg}.txt`, `pop_{wall,ftg}.txt`. Command: `python3 tools/behavior/car_copy_run.py laps|popup`.

## Pass criteria (written before the runs)
- Laps (SPRINT S6): the loop must show the 5 Dec behaviour of the wall driver (stop at a tight right-hand corner at 0.7 m/s, not at 0.3 / 0.5); FTG for Phase C step C1: one lap, no contact, no stop at 0.3 / 0.5 / 0.7 m/s with both steering delays.
- Sudden box (SPRINT S6, 8 Dec): **never touch the box**; swerve where possible, otherwise stop.

## 1. Laps — 23.0 m clockwise loop, lane 1.1 m, one R 0.80 m bend (top right)
| mode | delay | 0.3 | 0.5 | 0.7 | 1.0 m/s |
|---|---|---|---|---|---|
| wall | 0.15 s | LAP, 0.076 m | LAP, 0.079 m | LAP, 0.070 m | LAP, 0.054 m |
| wall | 0.35 s | LAP, 0.070 m | LAP, 0.055 m | **DEAD_END stop** at (7.72, 4.38) = the R 0.80 top-right bend, after 15.1 m | **DEAD_END stop** at (−0.31, 0.89) = first bend, after 3.9 m |
| ftg | 0.15 s | LAP, 0.139 m | LAP, 0.141 m | LAP, 0.156 m | LAP, 0.120 m |
| ftg | 0.35 s | LAP, 0.142 m | LAP, 0.132 m | LAP, 0.124 m | LAP, 0.069 m |
(cells: outcome, smallest wall clearance over the run)

- **5 Dec reproduced in part:** the wall driver stops at 0.7 m/s in the tight right-hand bend, and not at 0.3 / 0.5 — only with the 0.35 s steering delay. On the car it was the **mux** guard that stopped it (3 of 4 segments at 0.7); here the **driver's own** guard check (same function) latched DEAD_END one step earlier. The copy track is not the team's track, so the place and count cannot be compared.
- **FTG passes the C1 criteria:** 8 / 8 laps, no stop, no contact, and 1.8–2.4× more wall clearance than the wall driver at 0.3–0.7 m/s.
- FTG at 1.0 m/s with the slow steering (0.35 s): lap, but 0.069 m clearance.

## 2. Sudden box — straight corridor, centred 0.25 m box 6 m ahead, appears when the car front is d m away
60 rows per mode (lanes 1.1 / 1.6 / 2.2 m × 0.3 / 0.5 / 0.7 / 1.0 m/s × d 0.6 / 0.8 / 1.0 / 1.5 / 2.0 m), steering delay 0.15 s.
| lane | 0.3 – 0.7 m/s | 1.0 m/s |
|---|---|---|
| 1.1 m | both modes: STOP (driver DEAD_END) in 30 / 30; box clearance wall ≥ 0.299 m, ftg ≥ 0.292 m | STOP 10 / 10; box ≥ 0.143 (wall) / ≥ 0.137 m (ftg) |
| 1.6 m | both modes: STOP 30 / 30; box ≥ 0.179 (wall) / ≥ 0.118 m (ftg) | **CONTACT in 9 / 10** (wall 4 / 5: d 0.8–2.0, ftg 5 / 5); the 10th (wall, d 0.6) stopped 0.037 m short — **FAIL** |
| 2.2 m | ftg: **swerved past the box** in 13 / 15 (stopped at 0.3 m/s with d 0.6 / 0.8), box clearance 0.031–0.181 m; wall: passed 15 / 15 but drove 0.56 m off centre (keeps 0.55 m to one wall), so the box was never in its path — not a swerve | ftg swerved 5 / 5, box 0.095–0.241 m; wall passed 5 / 5 off centre |

- **Box criterion fails at 1.0 m/s in the 1.6 m lane**, even when the box is visible from 2 m. Log (wall, d 2.0): from 1.2 m before the box the driver keeps finding a slightly shifted steering whose 0.8 m swept check misses the box or is "unknown only" (waived by the low-visibility test), so neither the driver nor the mux stops; DEAD_END comes 0.38 m before the box, less than the 0.43 m + one tick the car needs at 1.0 m/s. Steering delay is not the cause: 0.0 s gives the same contact.
- Same case with a longer **mux** travel (driver unchanged): 1.0 m → GUARD_STOP, no contact, box ≥ 0.285 m (4 / 4 rows); 1.2 m → ftg stopped 1 s after the start, still speeding up (0.3 m/s), with no box near (walls of the 1.6 m lane inside the longer arc). The team's `guard_speed_dependent` gives 0.80 m at 1.0 m/s (floor), so it would not change this row.
- Swerving only happened in the 2.2 m lane. In 1.1 and 1.6 m lanes both drivers stop: neither the driver's guard search nor the 0.8 m single-arc check finds a steering that is clear all the way past a centred box.

## What this means for Phase C
1. **FTG on the car (C1) at 0.3–0.7 m/s: go**, as planned; 1.0 m/s only after the copy-track result is checked on the real track (0.069 m with slow steering).
2. **Boxes on the car: ≤ 0.7 m/s.** At 1.0 m/s the current mux check (0.8 m) can be too late — question for Moatasem / Zaid (Q11): mux travel ≥ 1.0 m at 1.0 m/s.
3. **In the 1.1 m track lane a box means STOP, not swerve**, with both drivers. Box avoidance (Gate B / C) needs a wider place (≥ 2 m here) or a check along the planned path (S7).

## Limits
Synthetic walls (no clutter, no reflections), silent beams random (on the car they cluster on dark / glancing walls), pose exact (no AMCL error), brake profile fitted (decision 010), copy track ≠ team track. The bag replay S4 is still needed for the real scans.
