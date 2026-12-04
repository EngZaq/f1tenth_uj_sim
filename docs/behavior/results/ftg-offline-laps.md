Report: Ch. 4 · Req: F3

# Follow-the-Gap: offline closed-loop laps on the team track (1 Dec 2026)

**Setup.** `tools/behavior/ftg_offline_laps.py`: map `uj_technical_loop_v1` (35.3 m centerline, half-width 0.54–0.76 m, tightest centerline radius 1.05 m); kinematic bicycle, wheelbase 0.33 m; LiDAR 0.10 m ahead of the reference point, 1081 beams over 270°, 1 cm noise, 30 Hz; crash = wall point inside the body box. 4 starts on the centerline (indices 0, 175, 350, 525 of 700), facing along it. Speed 0.5–1.0 m/s. This is a kinematic model, not the Gym and not the car: it shows the logic can lap the geometry, nothing about tyre slip or delays.

**Pass criterion (set before the runs):** 1 full lap from all 4 starts, no crash, no stall.

## Results
| Version | max_steer (rad) | Result (4 starts) | Lap time |
|---|---|---|---|
| decision 002: speed cone 40°, farthest aim | 0.10 | stall 4/4 (0.03 laps) | – |
| same | 0.42 | stall 4/4 (0.02–0.04 laps) | – |
| in-path speed, farthest | 0.42 | stall 4/4 | – |
| in-path + disparity, farthest | 0.42 | stall 4/4 (0.06–0.18 laps) | – |
| **in-path + disparity, centre** (decision 003, defaults) | 0.4189 | **lap 4/4** | 40.0–40.1 s |
| same | 0.30 | lap 4/4 | 42.6 s |
| same | 0.25 | lap 4/4 | 44.7–44.8 s |
| same | 0.20 | lap 4/4 | 48.4–48.5 s |
| same | 0.15 | lap 4/4 | 57.4–57.5 s |
| same | 0.10 | **stall 4/4** (0.07–0.34 laps) | – |

**Findings.**
- The final version laps from every start for steering limits ≥ 0.15 rad. At 0.10 rad it cannot: the turning radius (3.3 m) is too large for this track.
- The real car must reach at least about 0.15 rad at the wheels on a track with corners like this one (S0.4). The car repo's servo mapping allows about −0.62 to +0.52 rad to be commanded; the real wheel angle must be measured (turning-circle test).

**Not yet shown:** a run in the Gym simulator (sim run 2), boxes on the track, and anything on the real car.
