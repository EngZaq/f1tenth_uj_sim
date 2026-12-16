Report: Ch. 4 · Req: M2 (tasks 2.2, 2.3)

# Moving boxes in the closed loop (16 Dec)

Tool: `tools/behavior/moving_box_run.py`. Stadium track (B: 2 m straights, bends R 1.2 m, lane 1.2 m), behaviour driver at 0.5 m/s on the racing line, FTG fallback with the 13 Dec parameters, the team's guard + mux gate, steering delay 0.15 s, 2 % beam dropouts. Moving layer = `motion_core.MovingLayer` (tracker → Frenet class → TRAIL / YIELD), off by default (`BehaviorDriverParams.moving`).

Pass criteria (written before the run): no contact; box clearance ≥ 0.20 m; the lap completes once the box leaves.

| Case | Layer | Outcome | Lap time | Box clearance | What happened |
|---|---|---|---|---|---|
| no box | off / on | DONE / DONE | 23.8 / 23.8 s | — | identical: the layer changes nothing without a moving box |
| same direction, 0.25 m/s, 2.5 m ahead | off | DONE | 51.2 s | > 0.9 m | planner STOP / AVOID cycles behind the box |
| same direction | on | DONE | **47.1 s** | > 0.9 m | STOP 0.4–3.5 s (not classified yet), then TRAIL behind it |
| box stops after 6 s in the lane centre | off / on | wait (timeout) | — | > 0.9 m | the car waits behind it: correct, 0.48 m each side < 0.5 m |
| crossing at 0.3 m/s, ~2 m ahead | off | DONE | 27.2 s | > 0.9 m | STOP, then AVOID (swerves) |
| crossing | on | DONE | 27.1 s | > 0.9 m | STOP, **YIELD** 6.3–7.7 s, then FOLLOW on the line (no swerve) |
| oncoming at 0.2 m/s | off / on | guard stop | — | > 0.9 m | the car stops / yields; the box then enters the mux's 0.8 m zone of the stopped car → latched stop (re-arm) |

`> 0.9 m` = the box never came within 1.2 m of the car centre (the loop measures only nearer boxes).

Limits: a new moving box is a still box for the planner for its first 0.5–1 s (confirm 3 hits + class hold 0.2 s + speed above 0.10 m/s), so the car may stop briefly before it trails. Unit tests: tracker 25, classify / predict / layer 26 (`test_motion_core.py`); the behaviour suite 431 passed (the 2 car-contract tests need the car repo on `ahmad/ftg-deep-aim`).

Update 16 Dec afternoon: with the displacement gate (F30, from the real bags, [tracker-real-bags-20261215.md](tracker-real-bags-20261215.md)) the same runs give: no box 23.8 s; same direction 50.9 s (TRAIL only in short spells: the 0.25 m/s box needs 1.4 s of tracking to count as moving, and the sim detector loses it for seconds in the bends); crossing YIELD 7.0–7.7 s, then the same short AVOID as without the layer, 27.2 s; oncoming guard stop as before. No contact in any case.
