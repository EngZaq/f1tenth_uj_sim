Report: Ch. 4 · Req: P12, S6

# Car-copy loop: laps and sudden boxes with the team's driver and mux guard (9 Dec 2026, workspace)

**Re-run 9 Dec ~12:00 after a loop fix (all numbers below are from the re-run):** the team mux runs its swept-path
check on EVERY AUTO command, speed 0 included, and checks it before accepting a zero request
(`physical_drive_mux.py` tick + `evaluate_request`); the first loop checked only commands with speed > 0. Result of
the fix: **no outcome changed in any row** (laps 16 / 16 identical, box rows 111 / 111 identical outcomes); after a
driver stop near a box the mux now also latches STOP (`+mux STOP` in the raw files), and the held steering after that
latch moves some clearances by a few mm. Unit test: `test_mux_checks_zero_speed_commands_too`.

Code under test: the team's `reactive_driver.Driver` (modes `wall` and `ftg`, car branch `ahmad/ftg-mode`, `FTG_CORE_SOURCE` sha256 `6660e0a76930`) and the team's mux check (`swept_path_guard` default travel 0.8 m + `auto_path_gate`), run in `car_copy_core.py` (module doc `modules/car_copy.md`, brake model decision 010).
Setup for every row: scan 30 Hz, driver and mux 20 Hz, silent beams 2 % run starts (mean 4 beams), mux `auto_low_visibility_test` ON (as on 5 Dec; with it OFF the mux refused at the first tick with `SWEEP_UNKNOWN_CORRIDOR_TOO_WIDE`, every mode), driver defaults except `mode` and `speed_mps`.
Clearance = gap between the car body incl. wheels (0.31 m wide) and the nearest wall / box; `inf` = farther than ~0.85 m.
Raw output: `car-copy-2026-12-09/laps_{wall,ftg}.txt`, `pop_{wall,ftg}.txt`, `planner.txt`, `behavior.txt`. Command: `python3 tools/behavior/car_copy_run.py laps|popup|planner|behavior`.
Box gap `-` in the raw files = the car stopped more than ~0.77 m before the box face (the gap is only measured within 1.2 m of the rear axle).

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

## What this means for Phase C (parts 1–2; parts 3–4: `sim-phase-summary.md`)
1. **FTG on the car (C1) at 0.3–0.7 m/s: go**, as planned; 1.0 m/s only after the copy-track result is checked on the real track (0.069 m with slow steering).
2. **Boxes on the car: ≤ 0.7 m/s.** At 1.0 m/s the current mux check (0.8 m) can be too late — question for Moatasem / Zaid (Q11): mux travel ≥ 1.0 m at 1.0 m/s.
3. **In the 1.1 m track lane a box means STOP, not swerve**, with both drivers. Box avoidance (Gate B / C) needs a wider place (≥ 2 m here) or a check along the planned path (S7).

## 3. Planner driver (S7, N3c): our planner + the team's `Tracker` + the team's guard selection
Same loop, `PlanDriver` (`planner_driver_core.py`), lane limits from the lane width, steering delay 0.15 / 0.35 s.
| | 0.3 | 0.5 | 0.7 | 1.0 m/s |
|---|---|---|---|---|
| laps, delay 0.15 s | LAP, 0.224 m | LAP, 0.230 m | LAP, 0.226 m | LAP, 0.236 m |
| laps, delay 0.35 s | LAP, 0.223 m | LAP, 0.238 m | LAP, 0.214 m | LAP, 0.165 m |
**8 / 8 laps, no stop, no contact; wall clearance 0.165–0.238 m** (FTG 0.069–0.156, wall driver 0.034–0.079 m).
In the R 0.80 m bend the planner leaves the centreline by one offset step (labelled AVOID with no box): the bend needs
κ 1.25, the planner keeps 5 % of the 0.315 rad lock in reserve (κ max 1.19). The team's 5 Dec path has the same
hairpin (κ 1.242).

Sudden centred box, 63 rows (lanes 1.1 / 1.6 / 2.2 m × 0.3 / 0.5 / 0.7 m/s × seen at 0.6 / 0.8 / 1.0 / 1.5 / 2.0 /
3.0 / 4.0 m):
| lane | box seen ≤ 2.0 m before | box seen 3.0–4.0 m before |
|---|---|---|
| 1.1 m | STOP 15 / 15, box gap ≥ 0.296 m | STOP 6 / 6, early (> 0.77 m before the box) |
| 1.6 m | STOP 15 / 15, box gap ≥ 0.175 m | STOP 6 / 6, early |
| 2.2 m | STOP 15 / 15, box gap ≥ 0.106 m | **swerved past 6 / 6**, box gap 0.127–0.343 m |
**0 contacts in 63 rows.** The planner's shortest shift is 2 m, so a box seen at 2 m or less is always a stop; in the
1.6 m lane the largest offset the lane allows (0.45 m) does not clear the box by the planner's 0.10 m margin once the
detector's circle and the 0.07 m inflation are added, so it stops there too (the next offset, 0.60 m, needs a lane
≥ 1.61 m). In 29 of the 57 stops the mux also latched STOP (the car stood inside its 0.8 m check).

## 4. Behaviour driver (S8, F16c): planner + FTG fallback + FSM in one driver
`behavior_driver_core.py` with `PlanDriver` (latch off), the team's `Driver` mode ftg, the F16 FSM; team mux guard;
steering delay 0.15 s. Copy track (lane 1.1 m) unless noted. AMCL quality is injected (the pose itself is exact).
Rows at 0.5 m/s (all 15 rows 0.3 / 0.5 / 0.7: `car-copy-2026-12-09/behavior.txt`; 0.3 and 0.7 summarised below):
| scenario | result | states |
|---|---|---|
| lap | LAP, wall 0.230 m | FOLLOW → AVOID (hairpin, no box) → RETURN → FOLLOW |
| pose lost (AMCL std 0.5 m, 12–18 s) | LAP, wall 0.176 m, **no stop** | FOLLOW → FALLBACK at 12.4 s (0.4 s after the fault) → RETURN at 19.0 s (1.0 s after) → FOLLOW |
| box wait (centred box at 5 m, taken away at 30 s), `blocked_action stop` | LAP, no contact | FOLLOW → STOP at 5.4 s (far from the box, no mux latch) → FOLLOW at 32.4 s → … |
| box ftg (same box), `blocked_action ftg` | **stopped 0.041 m from the box** (FTG's own DEAD_END, then mux STOP), no contact | FOLLOW → STOP 5.4 s → FALLBACK 8.4 s → FTG crept to the box |
| box avoid (2.2 m corridor, box at 5 m) | passed, box gap 0.294 m | FOLLOW → AVOID → RETURN → FOLLOW |

0.3 / 0.7 m/s: lap and pose lost → LAP with no stop at both (pose lost: FALLBACK at 12.4 s, back after the fault);
box wait → STOP far from the box, goes on after the box is taken away, LAP at both; box avoid → passed, box gap
0.242 m (0.3) / 0.349 m (0.7); box ftg → FTG's DEAD_END 0.599 m (0.3) / 0.279 m (0.7) from the box. 0 contacts in
15 / 15. The 13:50 change (below) left the 0.5 m/s rows identical (re-run).

Before the 12:20 fix the pose-lost row ended in a mux STOP at the handover (zero command with straight wheels in a
bend); after the fix it runs through. **`blocked_action ftg` is not safe enough** (4 cm): the default stays `stop`
(answers Q4 from the sim side; the team decides).

## Limits
Synthetic walls (no clutter, no reflections), silent beams random (on the car they cluster on dark / glancing walls), pose exact (no AMCL error), brake profile fitted (decision 010), copy track ≠ team track. The bag replay S4 is still needed for the real scans.
