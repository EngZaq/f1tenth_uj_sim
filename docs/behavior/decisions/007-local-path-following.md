Report: 3.7.4 · Req: F4

# 007 — The local planner node follows its own path (Pure Pursuit inside N3)

Date: 3 Dec 2026

## Context
- The local planner (F10–F15) picks a new path every cycle (20 Hz). Something has to steer along it.
- The team's Pure Pursuit (`src/f1tenth_control/.../pure_pursuit.py`, `tools/localization/amcl_autonomous_drive.py`) reads a **fixed waypoint file** at start-up. It cannot follow a path that changes every cycle.
- The car pose must not come from simulator ground truth topics. The code must be identical in the sim and on the car.

## Options
1. Change the team's Pure Pursuit so it subscribes to `/local_path`. That touches their code and their tested node.
2. Republish the local path as a file. Too slow and fragile at 20 Hz.
3. **Follow the path inside our node: a small Pure Pursuit (`follow_core.pure_pursuit`) using the same algorithm and lookahead as the team's (0.8 m).**

## Decision
Option 3.
- The pose comes from TF `frame_id ← base_frame` (sim `map ← ego_racecar/base_link`, car `map ← base_link`). In the sim that TF is the simulator's own; on the car it's the team's localization. Only the launch changes.
- The wheelbase is a parameter: 0.33 m in the sim (Gym), 0.26 m on the car (team `vehicle_params.yaml`). The **same value** goes into the feasibility check (`PlannerParams.wheelbase`) and into Pure Pursuit.
- Obstacles count only when seen in 2 messages in a row (`confirm_obstacles`, 0.3 m).
- Speed is 0 when the pose is older than 0.25 s, when the detector has been silent for 0.5 s, or when no path is free. On Ctrl-C the node sends speed 0 for 0.3 s.

## Why
- It needs no change to team code, and one tested function does the steering.
- Using the same wheelbase in the planner and the follower means a path the planner calls steerable really is steerable for the follower.

## Found while building N3 (offline closed loop, `tools/behavior/lp_offline_run.py`)
Three planner flaws, each fixed with a test that failed first:
1. **Too-short hold → deadlock.** Every candidate held its offset only 1 m, so with a box 5 m ahead all candidates shifted back right at the box and collided. The car stopped for good. Now the offset is held until 1 m past the furthest box within 6 m (`horizon`).
2. **Trapped beside a box.** When tracking error put the car 1–2 cm inside the 0.10 m margin while passing a box, every path "collided", and the car stopped beside the box. Now, for a box beside the car (centre at most 0.5 m ahead of the rear axle) that the car is already sideways clear of, the margin is lowered to the current sideways gap. Boxes ahead keep the full margin.
3. **Box behind.** A box behind the rear axle gets no margin, only the no-contact check, because driving on only moves away from it.

4. **Shift restarted flat every cycle (found in the Gym, run R3a).** Each re-plan started the shift with zero sideways slope, so the target slid 2 m ahead with the car. Before the box at s ≈ 1 m the planner chose +0.30, then +0.45 m, but the car stayed at d ≈ +0.06 for 3 s and stopped blocked 0.7 m before the box. Now the shift starts with the car's current sideways slope (`frenet_slope` = tan(yaw − route heading)), so a shift already under way continues. A test drives a re-planned shift and requires the car to reach within 5 cm of 0.45 m by 4 m; a second test shows the flat restart falls short (the bug).

5. **Detector flicker (Gym run R3a, after fix 4).** In the corner before the box at s ≈ 1 m, the detector lost the box for ~1.5 s (`n_obs=0`), the planner went back to the line, and the box reappeared 0.6 m ahead → STOP BLOCKED. Now a confirmed box is remembered in the map frame for 2 s after the detector drops it (`follow_core.remember_obstacles`, parameter `obstacle_memory`). Offline, with a detector that drops 30 % of detections and sees only ±60°: without memory 3/3 runs hit a box; with 2 s memory 0/3, and 0 contacts / 0 blocked on all 8 starts at sim and car limits.

6. **Detected boxes too small (Gym run R3a).** The bag summary showed the LiDAR 0.19 m from box 2's surface every lap, i.e. about 3–4 cm body clearance where 10 cm was planned. The detector's circle covers only the visible face (radius = half the visible width) and its centre sits slightly toward the car, so a 0.25 m box looks 5–7 cm smaller or closer than it is. Now the node adds `obstacle_inflate` = 0.07 m to every detected radius (both YAMLs; a test requires ≥ 0.05 m). The track has room: at every box the free side is ≥ 0.82 m wide, and 0.155 + 0.10 + 0.195 = 0.45 m is needed.

7. **The car lags its path, so re-planning from the car never builds up the shift (Gym full stack, 4 Dec).** Before the box at s ≈ 0.5 m, offset +0.30 was planned for 4 s while the car's d went only 0.01 → 0.07 (hard right-hand corner). Before the box at s ≈ 9.7 m, the car reached −0.30 and drifted back to −0.20 while −0.30 was planned, ending inside the margin → STOP BLOCKED. This happened at both boxes on every lap (33.6 s stopped in 270 s). Now each new plan starts **on the previous plan** (its d and slope at the car's s) when the car is within 0.20 m of it (`follow_core.stitch_start`, "stitching", parameter `stitch_tol`). If that start is blocked, the planner tries again from the car. Also, AVOID is only shown when a box offset is planned or |d| > 0.25 m; 0.10 m labelled ordinary corner tracking as AVOID and slowed the car to 0.6 m/s.
   - Test: a car with a 0.06 rad steering bias reaches < 0.30 of a 0.45 m shift without stitching and > 0.42 with it; without bias, stitching overshoots by < 7 cm.
   - Offline loop, flaky detector, steering bias ±0.04 rad: closest box-corner clearance improves from 3 mm / 10 mm to 23 mm / 43 mm (uninflated boxes), 0 contacts, 0 blocked. Car limits: 4/4 laps, 0 contacts, 0 blocked.

## Evidence
- `tests/behavior`: 187 passed (222 with fix 4 and the state machine). New tests: 20 in `test_follow_core.py` (including closed-loop Pure Pursuit) + 4 YAML tests; 6 new `PlanTest` cases (deadlock, hold past the box, beside the box, box behind, close box keeps the full margin, wheelbase is used).
- Offline loop, 3 boxes as in `run_sim_boxes.zsh`, 4 starts each:
  - Sim limits (0.4189 rad, 0.33 m, 1 m/s): 4/4 laps, 0 contacts, 0 blocked cycles.
  - **Car limits (0.315 rad, 0.26 m, 0.3 m/s): 4/4 laps, 0 contacts, 0 blocked cycles**, closest box corner 0.051 m (box radius + planned margin 0.10 m).
- The node file run against stand-in ROS classes: 1.18 laps in 55 s, 0 contacts, FOLLOW/AVOID switching; a stale pose stops it; a silent detector stops it.

## Limits
- The Gym car has a 0.33 m wheelbase. With the car's 0.315 rad on that longer car, the box near s = 1 m can't be passed and the planner stops (safe). So Gym runs use sim limits, and the car's limits are covered by the offline loop.
- The margin is measured to the box **radius** the detector reports. Box corners stick out up to 5 cm further, so the corner clearance is about 0.05 m.
