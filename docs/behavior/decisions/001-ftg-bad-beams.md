Report: 3.7.4 · Req: F3, S3

# 001: How Follow-the-Gap treats bad LiDAR beams

**Context.** A LaserScan contains beams with no valid range: `inf` (nothing within range) and `NaN` or 0 (an invalid measurement, e.g. a dark or shiny surface or a beam blocked at the sensor). Follow-the-Gap needs every beam to be either free or blocked.

**Options.**
1. Treat all bad beams as free (set them to max_range).
2. Treat all bad beams as blocked (set them to 0).
3. Split by meaning: `inf` is free, `NaN`/≤0 is blocked.
4. Fill bad beams from their neighbours (interpolation).

**Decision.** Option 3.

**Why.** `inf` is a real statement by the sensor ("nothing out to max range"), so marking it blocked would close open track. `NaN` says nothing about what is there; calling it free could aim the car at an object the LiDAR failed to see, which is unsafe for a fallback planner. Interpolation (4) can invent free space across an unseen object.

**Consequences.** Dropouts on dark or shiny surfaces narrow the gaps, so the car is more cautious, not less. This must be checked on a real LakiBeam bag: if dropouts are frequent enough to close real gaps, revisit (e.g. blocked only when ≥ 2 NaNs in a row).
