Report: 3.7.4 · Req: F3, S3

# 003: Follow-the-Gap in corners: in-path speed check, disparity extender, centre aim, sim steering limit

**Context.** Sim run 1 (1 Dec) ended with the car stopped 0.09 m from a wall within about 3 s. An offline closed-loop replay on the team map (`tools/behavior/ftg_offline_laps.py`) showed three causes:
1. With ±0.10 rad the minimum turning radius is 0.33 / tan 0.10 = 3.3 m, but the track's centerline corners go down to 1.05 m. No planner can lap it.
2. The speed rule (decision 002) stopped the car whenever any beam within ±20° was closer than 0.4 m. In a corner that is the wall *beside* the path, so the car stopped and could never move again.
3. "Farthest" aim picked the deepest beam, which sits right at the inside edge of each corner. The car drove along the corner wall and clipped it.

**Options.** (2) keep the cone / check only the car's straight path. (3) farthest / centre aim; with or without a disparity extender. (1) keep 0.10 rad in the sim / use the simulator's 0.4189 rad.

**Decision.**
- Speed uses the forward distance to the nearest point **inside the car's straight path** (|y| ≤ `path_half_width` = 0.20 m). This replaces `speed_fov_deg` from decision 002.
- New step `extend_disparities` (F2b): at each corner edge (range jump > 0.3 m) the nearer range is copied over the beams covering 0.25 m on the far side.
- Default `aim_mode` = `centre`.
- `ftg_sim.yaml` uses the simulator's steering limit (0.4189 rad). This replaces part (b) of decision 002. `ftg_car.yaml` keeps 0.10 rad until S0.4 is measured.

**Why.** Offline, 4 start points around the track, 1 lap each (1 Dec):
| Version | Result |
|---|---|
| speed cone, farthest, 0.42 rad | stall at every start (0.02–0.04 laps) |
| in-path speed, farthest, 0.42 rad | stall at every start |
| in-path + disparity, farthest, 0.42 rad | stall at every start (0.06–0.18 laps) |
| in-path + disparity, **centre**, 0.42 / 0.30 / 0.25 / 0.20 rad | **lap at every start**: 40 / 43 / 45 / 48 s |

The disparity extender is the standard F1TENTH fix for corner clipping. Centre aim keeps the car in the middle of the open space, which is what a fallback planner should do on a narrow track.

**Consequences.** The car is slower in corners and does not take a racing line. That is acceptable for the fallback. The minimum steering the real car needs on a track like this is given by the sweep in `results/ftg-offline-laps.md`; this is the number to compare with the S0.4 measurement.
