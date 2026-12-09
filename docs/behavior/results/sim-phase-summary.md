Report: Ch. 4 · Req: S1–S10 · 9 Dec 2026

# Phase S (simulation) summary: what was built, how it was tested, what goes to the car

Phase S rule (Ahmad, 6 Dec): finish the whole sim first, then test on the car one function at a time; nothing is
pushed to the team's car repo before it passed on the car. Evidence that does not come from Claude counts most:
the team's own self-tests, the team's own code inside our tests, Ahmad's laptop runs.

## Modules and evidence
| Module | Sim item | Evidence (laptop unless marked cloud) | Car form | Car step |
|---|---|---|---|---|
| Follow-the-Gap | S1 P1–P3 car mode; S3 P4 | 256 → 271 tests; offline laps 4/4; Gym 3 boxes, no stop; pushed `b7a5792`, `dcabb95` | `reactive_driver.py mode:=ftg` (car patch v2, vendored `ftg_core.py`) | C1 |
| FTG on the team driver | S2 P5 + P7b | 3 team self-tests PASS; contract test byte-identical + sha256; pushed `1cbb684` | same | C1 |
| Detector | S3 P6 (decision 009) | 15 detector tests; silent neighbours = cannot tell | vendored in the behaviour driver | C3 |
| Global path | S5 F7c / N2c | team `build_path` path; offline 4/4, 0 contacts; Gym lap with 3 boxes, no stop, no contact; pushed `0cd57ff` | team `race_path.py` CSV read directly | C2 |
| Car-copy loop | S6 P12 (decision 010) | 300 / 312 tests; quick runs identical to cloud; pushed `1cd5a16` | — (test tool) | before every car step |
| Planner driver | S7 N3c | cloud: 12 / 14 tests; car-copy 8/8 laps, 63 box rows, 0 contacts | in `behavior_driver.py` | C3 |
| Behaviour driver | S8 F16c | cloud: 11 / 12 tests; car node: 5 team self-tests PASS, contract test, break-on-purpose check; car-copy scenarios (results part 4) | `behavior_driver.py`, supervisor `--driver behavior` (car patch, laptop only) | C2–C4 |
| Car node in the Gym | S9 | laptop Gym: run A2 ~5.8 laps, 18 / 18 boxes avoided, 0 collisions, 20 Hz, 1 publisher; pose fault → FTG → back (FTG after 0.6–0.7 s: criterion 0.5 s missed, recorded); B centred box → STOP ×3; C `blocked_action ftg` → FTG after 3.0 s. Found + fixed: STOP for ever on a non-box reason (`results/sim-S9-gym-car-node.md`) | the car node itself | — |

## Car-copy findings that change the car plan
1. **Box runs only up to 0.7 m/s.** At 1.0 m/s both team-driver modes hit a centred box in a 1.6 m lane, even seen
   from 2 m: the mux checks 0.8 m of arc and the driver keeps finding shifted arcs that miss the box until it is
   0.38 m away. A 1.0 m check stopped in time; 1.2 m gave false stops (Q11 for Moatasem / Zaid).
2. **In the 1.1 m track lane a centred box means STOP**, for every driver. Swerving needs a place ≥ ~2 m wide (FTG,
   planner with ≥ 3 m warning).
3. **The mux checks zero-speed commands too.** A car standing within ~0.9 m of a box gets a latched STOP (re-arm);
   a STOP command with straight wheels in a bend also fails the check, so the behaviour driver bridges the 0.3 s
   pose-loss wait with FTG's command and keeps the wheels where they are when it stops (fixed 9 Dec, tested).
4. **Wall clearance on the copy track (all laps):** planner 0.165–0.238 m > FTG 0.069–0.156 m > team wall driver 0.034–0.079 m.
5. **The team path's hairpin (κ 1.242) is at the planner's steering reserve:** the planner takes a slightly wider
   line there (labelled AVOID without a box). Harmless; expected on the car.
6. The 5 Dec wall-driver stop at 0.7 m/s in the tight right bend is reproduced with the slow (0.35 s) steering.

## Not done in Phase S (and why)
- **S4 bag replay (P9):** the 5 Dec AUTO bags are not on Ahmad's laptop (searched 9 Dec). It runs as C1.0 on the car
  day's own bag (`reactive_driver.py --replay <run> --mode ftg|wall`), or when Moatasem copies the four runs.
- The copy track is not the team's track (its map is not in the repo); the copy loop has exact pose (no AMCL error)
  and random, not clustered, silent beams.

## Car test plans (pass criteria written before any car run)
`plans/car-C1-ftg.md` (FTG, Gate A) · `plans/car-C2-C4-behavior.md` (path, planner, FSM; Gates B, C).
