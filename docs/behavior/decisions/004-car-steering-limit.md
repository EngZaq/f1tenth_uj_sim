Report: 3.7.6 · Req: F3, F4, S3

# 004: Steering limit used on the real car

**Context.** Until 2 Dec our car parameter files used ±0.10 rad, a number that was not in the car repo. Offline and sim results showed this cannot even follow the team route (needs ~0.28 rad, peak curvature 0.88 1/m). On 2 Dec the team measured full-lock turning circles on the floor (T3, 0.3 m/s, new servo, identical 31.3 mm links):
| Side | Wheel angle | Turning radius (rear axle) | Circle | Outer front corner sweeps |
|---|---|---|---|---|
| Left | 20.3° = 0.354 rad | 0.70 m | ~1.40 m | ~1.71 m |
| Right | 18.1° = 0.315 rad | 0.80 m | ~1.60 m | ~1.89 m |
Team software limits now: left 0.349 rad, right 0.315 rad. Caveats from the team: ~5° (0.087 rad) steering backlash on the stand, ground value not yet measured; straight-ahead centre (servo 0.685) not yet checked by a straight drive.

**Options.** (1) Symmetric limit = the smaller side, 0.315 rad. (2) Separate left/right limits in every node. (3) Keep 0.10 rad.

**Decision.** (1) 0.315 rad in `ftg_car.yaml` and `drive_gate_car.yaml` (and later the planner's car file), symmetric.

**Why.** It is what the car can do on both sides, so no node can ask for more than the servo gives. Separate limits would add parameters and tests in every node for 0.035 rad (2°) more on the left. (3) is shown impossible (`results/ftg-offline-laps.md`: FTG stalls at 0.10 rad).

**Consequences.**
- Racing line (needs ~0.28 rad) fits with ~0.035 rad margin; the backlash (up to 0.087 rad) may eat that margin → keep car speeds low (≤ 0.8 m/s) until the ground value is measured.
- Follow-the-Gap: offline laps at 0.30 rad pass (42.6 s); around boxes the sim used up to 0.397 rad, so boxes on the car may need lower speed or more space. **To check next in the sim: FTG with boxes at max_steer 0.315.**
- Local planner: at 0.30 rad only long shifts stay feasible in corners (F12); the shift lengths 3/4 m will matter on the car.
- Revisit when the team has: ground backlash, a straight-drive centre check, and the left limit raised in software.
