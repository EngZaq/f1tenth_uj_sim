Report: Ch. 4 · Req: FTG speed ladder, track design

# FTG on three hose track shapes at 0.5 / 0.7 / 1.0 m/s (closed loop, 15 Dec)

Tool: `tools/behavior/track_shapes.py` (figure + FTG laps). Car-copy loop with the team's `reactive_driver.Driver` (mode ftg, the 13 Dec parameters), the team's swept-path guard and mux gate (car repo `cf3e2ad`), low-visibility waiver on. Shapes, all counter-clockwise unless noted:

| Shape | Outer size | Lane | Lap | Tightest bend | Hose needed |
|---|---|---|---|---|---|
| A ring (built 15 Dec, walls from the car's map) | 4.2 × 3.9 m | 1.15 m median | 8.7 m | R 1.14 m | 19.8 m |
| B stadium (2.0 m straights) | 5.6 × 3.6 m | 1.20 m | 11.5 m | R 1.20 m | 23.2 m |
| C the same stadium, clockwise | same | same | same | R 1.20 m (right turns) | 0 extra |

## 1. The 13 Dec unknown-speed cap sets the real speed
With `ftg_unknown_speed_mps 0.2` FTG never got above 0.40–0.58 m/s, even when set to 1.0: every "only unknown arcs" scan (43–48 % of scans here, 11–41 % on the car today) drops the speed to 0.2 m/s and it ramps up again at 0.5 m/s². This matches the car today (mean output speed 0.41 m/s in run 151308, 0.59 in run A at a 0.7 setting). Asking for 1.0 m/s only gives 1.0 m/s with the cap raised. `session.sh`'s own FTG default is cap = speed from 0.5 m/s; the 0.2 value is Moatasem's 13 Dec choice, so raising it is his call.

## 2. FTG with the cap raised: 3 laps each, two conditions (delay 0.15 s / 2 % dropouts, delay 0.25 s / 5 % dropouts)
| Shape | 0.7 (cap 0.7) | 1.0 (cap 0.5) | 1.0 (cap 1.0) |
|---|---|---|---|
| A ring | 3 laps, mean 0.66 m/s, wall ≥ 0.187 m | 3 laps, 0.48–0.51 m/s, wall ≥ 0.195 m | 3 laps, 0.89–0.93 m/s, wall **0.061 m** (delay 0.25) / 0.192 m |
| B stadium | 3 laps, 0.68–0.69 m/s, wall ≥ 0.334 m | 3 laps, 0.50–0.53 m/s, wall ≥ 0.351 m | 3 laps, 0.95–0.97 m/s, wall ≥ 0.268 m |
| C stadium clockwise | 3 laps, 0.69 m/s, wall ≥ 0.340 m | 3 laps, 0.50–0.53 m/s, wall ≥ 0.365 m | 3 laps, 0.94–0.96 m/s, wall ≥ 0.192 m |

No contact and no latched stop in any run. At 1.0 m/s the ring leaves only 6 cm to the wall with the slower steering: 1.0 m/s belongs on the stadium, not the ring.

Limits: the sim walls are clean lines; real hoses return fewer beams at glancing angles (the cause of the car's extra stops today). The sim says the speeds are possible, not that the car will have no stops.
