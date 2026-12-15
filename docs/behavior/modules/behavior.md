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

## F16c (9 Dec, S8): the behaviour FSM as one car driver — `tools/behavior/behavior_driver_core.py`
Req: F16c · One driver = one `/exploration/drive` publisher (the mux allows one; the supervisor checks it).
- `pose_ok(pose, pose_age, std_xy, std_yaw_deg, amcl_age, v, lim)` → (ok, reason): `NO_POSE`, `POSE_STALE` (> 0.2 s), `AMCL_COVARIANCE_TOO_LARGE` (xy std > 0.20 m or yaw std > 10°), `AMCL_STALE` (> 1.0 s while moving > 0.1 m/s). Same order and limits as the team's `pure_pursuit_driver` (`PoseLimits`). **Why the team's limits:** the same AMCL feeds both drivers; one set of numbers to tune.
- `BehaviorDriverParams.blocked_action` — `stop` (default) or `ftg`. `stop` sets the FSM's `blocked_time` to infinity: a box never hands over to FTG; the planner goes on when the path is free for 0.5 s. **Why stop is the default:** team question Q4 is open; stopping is the safe answer. On the car the mux latches STOP when the box is inside its 0.8 m check (found in the car-copy loop), so "wait" ends with the operator re-arming.
- `BehaviorDriver.step(scan, scan_t, pose_at_scan, pose, v_meas, now, mux_mode, ...)` — steps the planner driver (N3c, `latch_blocked` False; it gets **no pose** when `pose_ok` fails) and FTG (the team's `reactive_driver.Driver` mode ftg) every tick, so both stay warm; the F16 FSM picks: planner (FOLLOW / AVOID / RETURN), FTG (FALLBACK) or speed 0 (STOP). Scan older than 0.25 s → STOP.
- **Fix 9 Dec 12:20 (found by the car-copy loop after its mux fix):** during the FSM's 0.3 s pose-loss wait the planner has no pose; the driver sent speed 0 with straight wheels, which in a bend fails the mux's check of the zero command and latches STOP. Now a planner that cannot command is **bridged by FTG's command** (`used ftg`, `bridged true`), and STOP keeps the **last wheel angle**. **Why FTG and not "hold the last planner command":** FTG is computed from the current scan every tick and passes the same guard pre-check; an old planner command is blind.
- **Change 9 Dec 13:50 (Gym S9 run A: the car stood in STOP 15 s with a good pose):** (1) the planner's DEAD_END no longer latches inside the behaviour driver — it is reported as BLOCKED and the FSM stops and waits; (2) a refusal of the team `Tracker` (`XTE_TOO_LARGE`, `HEADING_ERROR_TOO_LARGE`) counts like a pose problem: FTG bridges at once and takes over after 0.3 s (FALLBACK), the planner comes back when its path is good again within 0.30 m of the line. **Why not STOP:** no box is the reason, so waiting can last for ever. Status now carries `planner_reason`.
- Tests (9 Dec, workspace) `tests/behavior/test_behavior_driver_core.py`: **12 passed, 1 skipped** (13 with `F1TENTH_CAR_REPO`; incl. the bridge, the held wheel angle and the Tracker refusal → FTG with speed > 0 all the time); planner: DEAD_END without latch inside the behaviour driver (13 + 2): `pose_ok` order and limits (incl. old AMCL while standing = ok, TF pose without std = ok); team values; bad `blocked_action` refused; FOLLOW uses the planner; AMCL std 0.5 from 1.0 to 3.0 s → still FOLLOW at 1.2 s (no flicker), FALLBACK with FTG's command at 1.5 s, still FALLBACK at 3.5 s, planner again at 4.5 s, the planner never got the bad pose; blocked 1–6 s with `stop` → STOP the whole time, planner at 6.75 s; with `ftg` → STOP at 3.5 s, FTG at 4.5 s; scan 0.3 s old → STOP; AVOID state. Team code: the 2.2 m lane box scenario goes FOLLOW → AVOID → RETURN → FOLLOW with no contact.

### On the car: `behavior_driver.py` (car patch `2026-12-09-car-behavior-driver.patch`, laptop branch only)
- `tools/real_car_tests/behavior_driver.py`: ROS node like `pure_pursuit_driver.py` (pose from TF or AMCL × odometry; the pose at the scan stamp for the boxes), publishes `/exploration/drive` only and `/behavior_driver/status` (JSON + the supervisor fields `mode behavior`, `speed_param`, `limits`). `--self-test` (synthetic, no ROS).
- `tools/real_car_tests/behavior/`: byte-identical copies of `behavior_core`, `behavior_driver_core`, `follow_core`, `frenet_core`, `local_planner_core`, `obstacle_detector_core`, `planner_driver_core`; `BEHAVIOR_SOURCES` holds their sha256; the node and the self-test refuse a changed copy.
- `auto_supervisor.py`: `DRIVERS['behavior']` (`/behavior_driver/status`, tag `auto_behavior`, bag + status + AMCL pose); every default unchanged.
- Checks (9 Dec, workspace, car repo `742792c` + FTG patch + this patch): `PASS reactive_driver`, `PASS pure_pursuit_driver`, `PASS auto_supervisor`, `PASS driver_replay_grid`, `PASS behavior_driver`; our `test_car_contract.py` 9 passed (behaviour copies identical + named, supervisor entry); **one byte appended to a car copy → contract test FAILS and the car self-test refuses** (then restored, both PASS).

## F16d (15 Dec) `obstacle_action`: FTG takes over for a box (default off)
- `FsmParams.obstacle_to_ftg` + `Inputs.obstacle`; `BehaviorDriverParams.obstacle_action` 'planner' (default) / 'ftg'. Obstacle = the planner has confirmed boxes (`n_obs` > 0) and shifts for one (`offset` ≠ 0) or is blocked. FOLLOW / AVOID / RETURN / STOP → FALLBACK at once; back when the box is off the path, the plan is good and |d| ≤ 0.30 m for 1.0 s.
- **Why default off:** on the 15 Dec track in closed loop FTG passes boxes 2–4 cm away, the planner 16 cm (decision 012, `results/hose-oval-takeover-20261215.md`).
- Tests (15 Dec): 8 FSM (off by default, from every planner state, stays while the box is on the path, back after 1 s, into RETURN when off the line, flicker resets, far from the line stays, no scan stops) + 5 driver (bad value refused, default goes around, box → FTG and back, blocked → FTG not STOP, an offset with no box is not an obstacle). Suite 502 passed.
