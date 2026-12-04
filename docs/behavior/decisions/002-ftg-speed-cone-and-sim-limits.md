Report: 3.7.4 · Req: F3, S3

# 002: Follow-the-Gap speed looks only ahead; the simulator uses the car's limits

**Context.** While building the Follow-the-Gap node (1 Dec), two choices came up:
(a) which beams count as the "closest obstacle" for the speed rule, and
(b) what steering and speed limits the simulator should use.

**Options.**
(a) Use the whole 180° view, or only a forward cone.
(b) Use the simulator's own limits (steering up to 0.42 rad, any speed), or the real car's limits (±0.10 rad, ≤ 1 m/s).

**Decision.** (a) A forward cone of 40° (`speed_fov_deg`). (b) The real car's limits in `ftg_sim.yaml`.

**Why.** (a) On the team track the side walls are about 0.8 m away. With the whole view they would always be the closest obstacle, and the car would crawl on every straight even with nothing ahead (seen in the corridor test on 1 Dec). A box beside the car is the gap finder's job, not the speed rule's. (b) The team route already uses about 0.15 rad in the sim, but the car can do only 0.10 rad. A sim lap with the real limit proves the car can physically follow the plan; a lap with the sim's own limit proves nothing for the car.

**Consequences.** (a) An object entering from the side at more than 20° does not slow the car until it is in the cone. That is acceptable at ≤ 1 m/s; revisit for faster runs. (b) Follow-the-Gap may fail tight corners in the sim. If so, that is a real finding for the car (slow down more or widen the steering after S0.4), not a sim problem to tune away.
