Report: 3.7.4 · Req: F4, S2

# Behaviour state machine (M6): who drives, each cycle

Purpose: one place decides whether the local planner drives (on the line, around a box, back to the line), Follow-the-Gap drives (localization lost, or blocked too long), or nobody drives (no LiDAR). Follow-the-Gap needs no map, so it is the fallback whenever the map-based planner can't be trusted.
Code: `tools/behavior/behavior_core.py` (pure Python, no ROS) · node `tools/behavior/behavior_node.py` · tests `tests/behavior/test_behavior_core.py`
Stage status: F16 ✔ workspace · N4 written · sim – · car –

## F16 `BehaviorFSM.step(Inputs) -> (state, source)`
| From | To | When (held for) |
|---|---|---|
| any | STOP | no LiDAR scan (immediately) |
| FOLLOW / AVOID / RETURN | FALLBACK (Follow-the-Gap) | pose lost ≥ 0.3 s |
| FOLLOW / AVOID / RETURN | STOP | planner finds no free path |
| FOLLOW / RETURN | AVOID | planner chose an offset (box) |
| AVOID | RETURN / FOLLOW | offset back to 0; RETURN if \|d\| > 0.10 m |
| RETURN | FOLLOW | \|d\| ≤ 0.10 m |
| STOP | FOLLOW / AVOID / RETURN | free path for 0.5 s |
| STOP | FALLBACK | still blocked after 3 s, or pose lost ≥ 0.3 s |
| FALLBACK | FOLLOW / AVOID / RETURN | pose and path good for 1.0 s and \|d\| ≤ 0.30 m |

- Why hysteresis (hold times): one bad message must never flip the mode. A flicker resets the timer (tested).
- Why FALLBACK after 3 s blocked: the planner's 0.10 m margin can be too strict in a tight spot; Follow-the-Gap uses the real gap. If that gap is also too small, Follow-the-Gap stops on its own.
- Tests (3 Dec, workspace): 22 cases, at least one per arrow above, plus flicker resets (STOP clear timer, FALLBACK pose timer), no-scan from three states, and the transition log with reasons.

## Node helpers
- `parse_status(text)`: local planner status line → pose_ok, plan_ok, offset, d. `STOP NO_POSE` = pose lost; `STOP BLOCKED` / `NO_OBSTACLE_MSG` = pose fine but no path; unknown text = nothing ok. Tests: 3.
- `pick_command(source, planner_age, ftg_age, timeout)`: forwards the chosen driver's command only if it is newer than 0.2 s, else speed 0. It never forwards the *other* driver. Tests: 2.

## Node N4 `behavior_node.py`
```
local_planner -> /planner/drive ─┐
ftg_node      -> /ftg/drive ─────┼─► behavior ──► drive_topic (sim /drive, car /drive_shadow)
/scan, /local_planner/status ────┘           └─► /behavior/state ("AVOID source=planner")
```
- A silent planner status (> 0.25 s) counts as pose and path lost, so a crashed planner leads to FALLBACK. No scan (> 0.25 s) leads to STOP. Speed 0 for 0.3 s on Ctrl-C.
- Car file `behavior_car.yaml`: `/drive_shadow`; the drivers' own topics are never `/drive`, `/drive_shadow` or `/exploration/drive` (test).
