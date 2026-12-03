Report: 3.6, 3.7.6 · Req: S1, S2, S3

# 005: On the real car, our planners plug into the team's mux; drive_gate stays in the simulator

**Context (3 Dec).** The team's real-car code is on branch `moatasem/real-car-tests` of `EngZaq/f1tenth_uj` (254 commits, last 2 Dec; `main` is still 24 Oct). It already contains the full command path we planned to build with `drive_gate` (S0.3), and more:
- `src/f1tenth_bringup/scripts/physical_drive_mux.py`: the only publisher of `/drive`. Inputs: `/manual/drive`, **`/exploration/drive` (AUTO input)**, `/joy`, `/control/request_mode`, `/control/auto_hold`. Command TTL 0.22 s; AUTO_ACTIVE only with a fresh auto hold, fresh `/odom_rf2o` and `/map`; per-side steering caps (`max_steer_left_rad` / `max_steer_right_rad`, default 0.10, ceiling 0.40); front-visibility thresholds; a swept-vehicle path guard (`physical_path_guard.py`) that can veto AUTO commands.
- `tools/real_car_tests/auto_supervisor.py`: PS4 **R1 held = AUTO deadman** (`/control/auto_hold`, 50 Hz), release or controller lost = brake, circle or any laptop key = KILL; refuses to start unless mux, driver, converter, caps, ERPM, **VESC timeout (250 ms)** and PS4 checks pass.
- `tools/real_car_tests/reactive_driver.py`: the team's own AUTO driver (wall following or follow-the-gap) on `/scan` → `/exploration/drive`, speed only while `/control/status` says AUTO_ACTIVE.
- Rules (`tools/real_car_tests/README.md`): nothing else may publish `/manual/drive`, `/joy`, `/control/request_mode`, `/commands/*`; **nothing may subscribe to `/drive`** (the mux counts subscribers and latches `ACTUATOR_GRAPH_OWNERSHIP_FAULT`) — this includes `ros2 bag record -a`.

**Options.** (1) Put our `drive_gate` between the planner and `/drive` on the car. (2) Publish our planners' commands on `/exploration/drive` and let the team's mux, supervisor and path guard decide.

**Decision.** (2). On the car our nodes publish only to `/exploration/drive` (live) or `/drive_shadow` (shadow), never to `/drive`, and do not subscribe to `/drive`. `drive_gate` stays as the simulator stand-in for the mux (the sim has no mux); its tests A–D remain valid evidence for the same safety rules.

**Why.** The team's chain is already tested on the real hardware, has more protection than ours (path guard, visibility checks, VESC timeout, KILL) and has one owner (Moatasem). A second gate would break their rule of a single `/drive` publisher and risk the ownership fault. Plugging into their AUTO input keeps both teams' work and gives one safety story for the report (S1 manual takeover, S2 command loss, S3 stop).

**Consequences.**
- `ftg_car.yaml`: live topic becomes `/exploration/drive` (shadow stays `/drive_shadow`); publish at ≥ 10 Hz so the 0.22 s TTL never expires; follow the team's convention of speed 0 unless `/control/status` = AUTO_ACTIVE (to add before the first live run).
- Car steering caps live in the mux launch arguments; our 0.315 rad (decision 004) must not exceed them.
- Never `ros2 bag record -a` on the car: record named topics only (the team's runner records the bag).
- Only one AUTO driver at a time: our FTG **or** the team's `reactive_driver.py`, agreed per run with Moatasem.
- AUTO needs fresh `/odom_rf2o` and `/map` (the team's test launch runs RF2O + SLAM), so even FTG runs with their full stack up.
- To agree with the team: running our node in their session, and the order of the first car runs (shadow on `/drive_shadow` first).
