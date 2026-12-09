Report: 3.7.5 · Req: P12, S6

# Car-copy loop (P12): the team's driver and mux guard on a car model that brakes and steers like the real car

Purpose: before any car run, find where a driver stops, scrapes or hits a box when the car brakes, steers and scans like the real one. Gym brakes about 10× harder than the car; this loop uses the measured brake distances.
Code: `tools/behavior/car_copy_core.py` (NumPy, no ROS) · runner `tools/behavior/car_copy_run.py` (imports the team's **real** `reactive_driver.Driver`, `swept_path_guard` and `auto_path_gate` from `F1TENTH_CAR_REPO`, branch `ahmad/ftg-mode`) · tests `tests/behavior/test_car_copy_core.py`
Stage status: sim ✔ (9 Dec, workspace) · laptop – · bag – · car –

## Loop (one tick = 0.01 s)
world (walls + boxes, a box can appear late) → scan at 30 Hz (1440 beams, silent beams) → driver at 20 Hz (team `Driver.decide`, mode `wall` or `ftg`) → mux at 20 Hz (team `swept_path_guard` on the command + `auto_path_gate`; not ready → STOP latched, like `physical_drive_mux.py`) → car model → pose. Ends at: DONE (lap / past the box), CONTACT (body touches a wall or box), GUARD_STOP / DRIVER_STOP (stop latched, car at rest), TIMEOUT.

## Functions
- `CarParams` — wheelbase 0.26, laser 0.215 m ahead of the rear axle, body −0.04…0.305 m × ±0.155 m (0.31 m wide incl. wheels; the guard's own chassis half width is 0.0985), brake dead time 0.27 s, brake deceleration 3.06 m/s², accel 1.0 m/s², steering delay 0.15 s (0.35 s = slow case), servo 3.0 rad/s, play 0.02 rad, locks left 0.349 / right 0.315 rad.
- `stop_distance(v, p)` — brake command → rest = v·t0 + v²/(2a). **Why this form, not one deceleration:** least-squares fit of the four measured stops (0.5 / 0.7 / 1.0 / 1.4 m/s) gives t0 0.27 s, a 3.06 m/s² with max error 0.014 m; a single deceleration cannot match 0.165 m at 0.5 and 0.445 m at 1.0 at the same time (decision 010).
- `Car(pose, p, v0)` · `command(t, speed, steer)` · `step(t, dt)` — kinematic bicycle about the rear axle; speed follows the command delayed by t0, then brakes at a (or speeds up at `accel`); steering follows the command delayed by `steer_delay_s`, moves at `steer_rate`, wheel lags the servo inside the play band.
- `raycast(segs, pose)` — same beam layout as the team's synthetic scan (`reactive_driver.raycast`: angle_min −π, 0.25°, beams outside −135.75…+134.25° = inf).
- `dropouts(r, rate, run, rng)` — silent beams: runs (mean `run` beams) start at a fraction `rate` of beams. Default runs: 2 %, mean 4 beams (≈ 8 % silent).
- `body_clearance(pts, pose, p)` — smallest distance from points to the body rectangle; 0 = contact.
- `World` (walls, boxes, dropouts) · `Box(x, y, half, appear_m)` — a box with `appear_m` appears when the car front is that close to it; contact with a box that is not shown yet still counts.
- `run(driver, world, car, guard, gate, done, ...)` → `RunResult` (outcome, t, reason, min wall / box clearance, v_max, stop speed, log).
- Worlds: `rounded_rect()` — 23.0 m clockwise loop (= the team's 5 Dec path length 23.045 m), lane 1.1 m, bends R 1.05 m and one R 0.80 m (the 5 Dec hairpin κ 1.242); **not the team's track** (its map is not in the repo). `corridor_world(length, lane)` — straight corridor for the box matrix. `Progress` — distance along a closed centreline.

## Tests (9 Dec, workspace)
`tests/behavior/test_car_copy_core.py`: **21 passed, 2 skipped** without the car repo; **23 passed** with `F1TENTH_CAR_REPO`. Covered: fit inside every measured brake band (±0.015 m); simulated stop = formula (±0.003 m) at 0.5 / 0.7 / 1.0 / 1.4 m/s; full speed still 0.25 s after the brake command; zero speed; steering silent before the delay, 0.15 rad after 0.05 s at 3 rad/s, reaches the command; per-side locks; play band (wheel 0.09 for servo 0.10; a 0.005 rad change inside the play does not move the wheel); circle diameter = 2·L/tan δ (±0.03 m); beam layout; wall 2 m ahead → 1.785 m; no walls → all inf; dropout fraction 2.5–5 %; body clearance (ahead, inside, beside, no points); track 23.0 m, start clearance 0.395 m; track turns right overall; pop-up box hidden until 1.0 m; straight into a box → CONTACT BOX; failing guard → GUARD_STOP with its reason; driver latch → DRIVER_STOP; DONE; steering into a wall → CONTACT WALL. With the car repo: box in the 1.1 m lane never touched (wall and ftg); **the team guard stops a driver that ignores a box before contact**.
Full suite: `tests/behavior` 300 passed, 12 skipped (no car repo) / 312 passed (with it).

## Results
`docs/behavior/results/car-copy-loop.md` (raw output in `docs/behavior/results/car-copy-2026-12-09/`).
