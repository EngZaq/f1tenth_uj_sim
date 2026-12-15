Report: Ch. 4 (test method) · Req: F3, F4

# 011: every module passes narrow AND wide sim worlds before the car

**Context (13–15 Dec).** All sim tests up to 13 Dec used 1.1 m lanes (the team's track). On the 13 Dec circle track (2+ m lanes) FTG wiggled, aimed at walls and once drove the lap backwards. That was first seen on the car, after a session had been spent.

**Options.**
1. Keep testing on the team's lane and fix problems after car runs.
2. A fixed set of narrow and wide worlds (`sim_worlds.py`) that every module must pass.
3. Wait for a map of each real track.

**Decision.** Option 2 now, and option 3 on top as soon as maps exist (a fresh map is made every session: R13). A module needs a row for every world in the `sim_worlds.py` table, with no CONTACT, before its car session. Any DEAD_END or wrong-way row is written down as a known limit.

**Why.** The car time is the scarce resource (about one session a week). A 5-minute sim table catches lane-width effects, which a narrow-only test cannot. Real maps alone come too late: the circle track was never mapped.
