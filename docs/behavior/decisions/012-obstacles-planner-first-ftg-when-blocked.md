# 012 Obstacles: the planner goes around, FTG takes over only when the planner is blocked

Date: 15 Dec 2026 · Report: 3.7.4 · Req: F16c, static objects (M1)

## Context
Architecture (Ahmad, 15 Dec): mapping lap with FTG, map + racing path, race laps on the path, FTG in the background. Question: should every obstacle hand the car to FTG ("FTG takes the driver"), or should the local planner handle it?

## Options
1. `obstacle_action planner` (existing): the planner shifts around a box when there is room, else STOP.
2. `obstacle_action ftg` (new, 15 Dec): a confirmed box on the path hands the car to FTG at once; the planner takes back over after 1 s with the box behind and the car within 0.30 m of the line.
3. `hybrid`: option 1, plus `blocked_action ftg` with `blocked_time` 1.0 s: FTG takes over only when the planner finds no free path.

## Evidence (closed loop, `tools/behavior/hose_oval_takeover.py`, the real 15 Dec track built from the car's map, team guard + mux gate)
| Case | Speed | planner | ftg | hybrid |
|---|---|---|---|---|
| no box | 0.5 / 0.7 | lap, wall 0.15 m | identical | identical |
| box, 0.70 m free beside it | 0.5 | passes, **0.156 m** from the box | passes, **0.036 m** from the box | = planner |
| box, 0.70 m free beside it | 0.7 | passes, **0.159 m** | passes, **0.035 m** | = planner |
| box centred, ~0.45 m each side | 0.5 | STOP (waits) | squeezes past at **0.021 m** | guard STOP at 0.52 m |
| box centred, ~0.45 m each side | 0.7 | STOP (waits) | squeezes past at 0.027 m | squeezes past at 0.026 m |

## Decision
Option 1 for the car (the planner goes around with ~0.16 m clearance, or stops when there is no room). FTG stays in the background for what it is good at: lost localisation, the tracker refusing, and no map. `obstacle_action ftg` stays in the code, default off, for comparison and the report.

## Why
FTG got past every box but 2–4 cm from it: its bubble and the mux's 0.8 m forward check do not protect the car's side while it turns past a box. The planner keeps 4–5 times more clearance where there is room, and stops where there is not (our rule: < 0.5 m beside the box → stop).
