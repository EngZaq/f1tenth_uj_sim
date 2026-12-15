Report: Ch. 4 · Req: F16c, M1

# Obstacles on the 15 Dec track: planner vs FTG takeover (closed loop, 15 Dec)

World: the 15 Dec hose track from the car's map (`data/behavior/maps_20261215/path_20261215.csv`: racing path + measured wall distance each side; ring about 4.4 m, lane 1.15 m median). Box 0.25 m at s = 4.4 m. Car-copy loop: team guard and mux gate (car repo `ahmad/ftg-deep-aim`), steering delay 0.15 s, 2 % beam dropouts, low-visibility waiver on. FTG with the 13 Dec car parameters.

Pass criteria (written before the run): no contact; ≥ 0.05 m to the box when passing; a stop where the gap is < 0.5 m.

| Case | v | planner | ftg (new) | hybrid |
|---|---|---|---|---|
| no box | 0.5 | DONE 18.2 s, wall 0.154 m | same | same |
| no box | 0.7 | DONE 13.5 s, wall 0.158 m | same | same |
| box centred | 0.5 | STOP, waits (PASS) | DONE, box **0.021 m** (FAIL) | guard STOP, box 0.516 m (PASS) |
| box centred | 0.7 | STOP, waits (PASS) | DONE, box 0.027 m (FAIL) | DONE, box 0.026 m (FAIL) |
| box, 0.70 m free | 0.5 | AVOID, box **0.156 m** (PASS) | FALLBACK, box 0.036 m (FAIL) | = planner (PASS) |
| box, 0.70 m free | 0.7 | AVOID, box 0.159 m (PASS) | FALLBACK, box 0.035 m (FAIL) | = planner (PASS) |

Decision 012: the planner handles boxes; FTG stays in the background for lost localisation. Unit tests for `obstacle_action`: 13 new (FSM 8, driver 5); whole suite 502 passed, 2 skipped.
