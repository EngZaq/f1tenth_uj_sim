Report: Ch. 4 · Req: F3, F4

# FTG on the sim test worlds (15 Dec)

**Setup:**
- `python3 tools/behavior/sim_worlds.py --quick`
- car repo `ahmad/ftg-deep-aim` (`00bd031`): the team's real `Driver` (mode ftg), `swept_path_guard`, `auto_path_gate` (low-visibility waiver on)
- 0.7 m/s, 1 lap, steering delay 0.15 s, 2 % silent beams, seed 0

**Settings:**
- **base** = the 13 Dec settings (`ftg_unknown_speed_mps` 0.2, `ftg_pursuit_max_dist_m` 0.6, wall push 1.0 m / 0.35 rad)
- **Fix 1:** base + `ftg_min_free_m` 1.6
- **Fix 2:** base + `ftg_aim_deep_frac` 0.7 + `ftg_max_range_m` 3.0

**Columns:** wiggle = steering std after removing its 2 s average (rad). Wall / box = closest the car body came (m); "> 1" = never closer than 1 m.

| World | base: outcome · wall · wiggle | Fix 1 | Fix 2 |
|---|---|---|---|
| lane 1.1 m | DONE · 0.334 · 0.063 | DONE · 0.244 · **0.036** | DONE · 0.284 · 0.056 |
| lane 1.5 m | DONE · 0.532 · 0.094 | DONE · 0.456 · **0.054** | DONE · 0.449 · 0.079 |
| lane 2.0 m | DONE · 0.687 · 0.125 | DONE · 0.716 · **0.078** | DONE · 0.695 · 0.105 |
| lane 2.5 m | DONE · 0.691 · 0.132 | DONE · > 1 · **0.101** | DONE · > 1 · 0.108 |
| lane 2.0 m + 2 boxes | DONE · 0.409 · box 0.151 · 0.120 | DONE · 0.497 · box **0.279** · **0.073** | **DEAD_END** at 25 % (box 0.292) |
| room 2.5 m, 2 pockets | **DEAD_END** at 16 % | **DEAD_END** at 15 % | **DEAD_END** at 16 % |

**What it shows**
1. **The sim now reproduces the car problem.** With the 13 Dec settings, wiggle doubles from the 1.1 m lane (0.063) to the 2.5 m lane (0.132). The narrow-only sim could not show this.
2. **Fix 1 is the best setting in every lane:**
   - wiggle −23 % to −43 % (lanes 1.1–2.5 m, about −40 % in most); with boxes −39 %
   - the box passed with almost twice the gap (0.279 vs 0.151 m)
   - 1.1 m lane: still a full lap, with 0.244 m to the wall
3. **Fix 2** helps less, and stopped at a box (DEAD_END). This agrees with the bag replay (`ftg-wide-fix-replay-20261215.md`). Keep it off.
4. **Every setting drives into the first pocket and stops (DEAD_END).** FTG takes the deepest opening even when it leaves the lap. It's the same failure as the 13 Dec lap reversal, and no gap setting fixes it. **A direction rule is needed before FTG is used in a room with openings (new task 0.3).** On the car: overlap the boundary hoses so there are no openings (runbook, track rules).

The speed was capped at 0.2 m/s by silent beams in the guard's path for much of every lap (lap times 47–72 s for 11–16 m). That matches the 13 Dec crawl.
