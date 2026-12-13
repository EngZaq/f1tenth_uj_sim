# How the GA racing line works (plain explanation, 14 Dec 2026)

For Zaid and Moatasem, to understand and present the AI course project. Every file named here is in
`tools/ai_racing_line/`.

## 1. The question
Given the map of the hall and the car's limits, which path around the track (the *line*) and which speed at every
point (the *speed profile*) give the fastest lap the car can really drive? A genetic algorithm (GA) searches for it;
the standard method from the F1TENTH world, the TUM minimum-curvature line, is the baseline it has to beat.

## 2. The pipeline, file by file

| Step | File | What it does |
|---|---|---|
| 1. Track | `track.py` | Reads the map (`map_clean.yaml/.pgm`) and the driven lap. Every 5 cm along the lap it measures how far left / right the car may go: at least 0.45 m from any wall and at most 0.6 m from the driven lap (the team's `race_path.py` rules). That band is the *corridor*. |
| 2. Line → lap time | `line.py` | Takes a line, computes its curvature (how sharply it bends at each point) and from that the fastest speed at each point, then the lap time. |
| 3. Search | `ga.py` | The genetic algorithm: tries many lines, keeps the fast ones, mixes and mutates them, repeats. |
| 4. Experiments | `run_all.py`, `formula_line.py` | Run the GA for each set of car limits, compare with TUM, export the line CSV (team format) and plots. |
| 5. Can the car follow it? | `closed_loop_check.py`, `closed_loop_formula.py` | A copy of the car's Pure Pursuit drives the line on a simulated car with the measured 0.26 s steering delay. |
| 6. Simulator | `gym/` | Runs the same lines in the F1TENTH Gym with the car's real Pure Pursuit file. |

## 3. How a line becomes a lap time (`line.py`)
1. **Curvature** κ at each point (1/radius; a 1 m radius corner has κ = 1).
2. **Corner speed limit**: the tyres can push the car sideways with at most `a_lat` m/s², and sideways acceleration
   is v²·κ, so v ≤ √(a_lat / κ). Also v ≤ v_max (3 m/s).
3. **Braking and accelerating**: a backward pass makes sure the car can slow down in time for each corner; a forward
   pass makes sure it can speed up only as fast as the motor allows.
4. **Lap time** = sum of (segment length / speed).

Two ways to do steps 2–3:
- **The car's Pure Pursuit rule** (`speed_profile`, identical to the car's code): cornering grip and braking are
  separate. The car is allowed to brake at full strength *and* corner at full grip at the same moment.
- **Race-car model, new** (`speed_profile_gg`, `Limits(gg=True)`): one grip budget for both, the *friction ellipse*
  (also called the g-g diagram): (a_long / a_long_max)² + (a_lat / a_lat_max)² ≤ 1. If the car uses 80 % of its
  grip to turn, only √(1 − 0.8²) = 60 % is left to brake or accelerate. This is how a Formula car drives:
  brake hard in a straight line, release the brake as it turns in, carry speed through the corner, and open the
  throttle as the steering straightens. Every serious lap-time model uses this (Velenis & Tsiotras 2008; Kapania et
  al. 2016; Heilmeier et al. 2019, which is the TUM work behind the baseline).

## 4. The genetic algorithm (`ga.py`)
- **Chromosome**: 24 numbers between 0 and 1 (36 on the longer technical track), one every ~1 m around the track.
  0 = right edge of the corridor, 1 = left edge. A smooth closed spline through these 24 points is the whole line,
  so every individual is a smooth, drivable-looking line.
- **Fitness** (smaller is better) = lap time + 0.05 × ∫(dκ/ds)² ds. The second term punishes a wiggly line
  (the steering would have to move a lot).
- **Constraints** (Deb's rule, Deb 2000): a line that leaves the corridor or needs more than 97 % of the team's 85 %
  steering limit ranks below every valid line, however fast. So the winner is always valid.
- **One generation**: keep the 2 best (elitism); pick parents by tournament (best of 3 random); mix two parents with
  simulated binary crossover (SBX, Deb & Agrawal 1995); mutate a few genes (small random change) and sometimes a
  "bump" that moves a whole stretch of the line; repeat until there are 100 children.
- **Run**: 100 individuals × 1500 generations = 150 000 lap-time evaluations, about 5 minutes on one core.
- **Two starts**: *seeded* (one individual starts as the TUM line, so the GA only has to improve it) and *random*
  (no individual is the TUM line). Both reach the same lap time within 0.03 s, so the result does not depend on
  where the search starts.

Genetic algorithms for the racing line are an established idea (Cardamone et al. 2010 and Botta et al. 2012 evolved
racing lines for TORCS / racing games). What is new here: the GA is run with the measured limits of a real small
car,
on the real hall map, against the TUM baseline, with a race-car grip model and a closed-loop check with the
car's measured steering delay.

## 5. Results on the hall map (14 Dec, `results_formula/`)
All lap times below are judged with the race-car model; every one of the 36 GA runs produced a valid line.

| Car limits (3 m/s top speed) | TUM line | GA made for the car's PP rule | **Race-car GA** | vs TUM |
|---|---|---|---|---|
| C: grip 1.5 m/s² (today's assumed value) | 10.35 s | 10.09 s | **10.07 s** | −2.7 % |
| D: grip 3 m/s² | 8.34 s | 8.36 s | **8.31 s** | −0.3 % |
| E: grip 5 m/s² | 7.55 s | 7.47 s | **7.43 s** | −1.6 % |

What it means:
- The race-car GA is fastest in every case.
- The GA made for the PP rule is *slower than TUM* in D once grip is shared: it learned to rely on braking and
  cornering at full strength at the same time, which a real tyre cannot do. Optimising with the wrong car model
  gives a line that is worse on the real car. That is a result worth a paragraph in the paper.
- In the hairpins the race-car line carries more speed: D minimum speed 2.04 m/s vs TUM 1.92 and GA-PP 1.71
  (`speed_D_3mps_lat3.png`). It takes the hairpins outside → inside → outside (`formula_D_3mps_lat3.png`).

**Can the car drive it?** (`closed_loop.txt`: copy of the car's Pure Pursuit, 0.26 s steering delay, 4 laps)
- 3 m/s, grip 1.5, no delay compensation (car default): TUM 10.10 s, max tracking error 0.31 m; race-car line
  with PP's speeds 9.80 s, 0.23 m; race-car line with its own speeds 10.15 s, **0.18 m**. All drivable.
- With PP `steer_delay_s` 0.25: TUM 9.95 s, race-car line 9.40 s with PP's speeds (−5.5 %), 9.83 s with its own.
- Grip 3 and 5 at 3 m/s need the delay compensation; without it every line (TUM too) trips the 0.4 m stop rule.
- This check uses a kinematic car: it cannot slide, so it can not show what happens past the grip limit. The PP
  speeds look faster here only because nothing in this model punishes using more grip than the tyres have.

### Same test on the Gym technical track
Technical track (Gym map `uj_technical_loop_v1`, 8 corners, 600 gens x 100, 36 control points, corridor 1.0 m,
`results_formula_technical/`, all 36 runs feasible, seeded and random starts within 0.06 s):

| scenario (v_max 3) | TUM | GA (PP rule) | race-car GA | vs TUM |
|---|---|---|---|---|
| C a_lat 1.5 | 15.933 | 16.033 | **15.922** | -0.1 % |
| D a_lat 3   | 12.130 | 12.010 | **11.943** | -1.5 % |
| E a_lat 5   | 11.235 | **11.191** | 11.194 | -0.4 % |

Closed loop there (3 laps, 0.26 s delay): in C without compensation the race-car line with its own speeds is clean
with the lowest tracking error (0.32 m; TUM 0.39 m), while the GA tuned on the PP rule trips the 0.4 m stop rule.
D is clean for every line only with steer_delay_s 0.25; E at 3 m/s is not clean for any line, TUM included
(the delay, not the line, is the limit there).

## 6. Honest limits
- `a_lat` (cornering grip) is **not measured** on the car yet. Scenario C uses the PP default 1.5 m/s²; D and E are
  "what if". A circle test at rising speed would fix this and decides which line to race.
- The race-car speeds reach the car only through a speed file. The car's PP has no speed-file input; in the Gym,
  `gym/pp_sim_fast.py --speed-csv` feeds it (simulation only, car file unchanged). On the car the line alone
  can be used today with PP's own speed rule.
- The hall track is an oval with two hairpins and the line may move only 0.6 m from the driven lap, so all good lines
  look alike; the gains are a few percent. A track with more corners shows more difference.

## 7. How to run it
```bash
cd ~/f1tenth_sim/tools/ai_racing_line
python3 line.py                                   # self-test of the speed models
python3 formula_line.py --gens 1500               # GA, 3 scenarios x (PP rule, race car) x 6 runs (~40 min, 4 cores)
python3 closed_loop_formula.py                    # can the car follow the lines at 3 m/s with the delay
python3 plot_formula.py                           # speed_*.png
python3 gym/run_gym_suite.py --car-repo ~/f1tenth_uj_car --only 'F-*'   # the race-car lines in the Gym (~25 min)
```

## 8. Papers to cite
- E. Velenis, P. Tsiotras, "Minimum-time travel for a vehicle with acceleration limits: theoretical analysis and
  receding-horizon implementation", J. Optimization Theory and Applications 138(2), 2008. (speed profile on a
  friction circle)
- N. R. Kapania, J. Subosits, J. C. Gerdes, "A sequential two-step algorithm for fast generation of vehicle racing
  trajectories", J. Dynamic Systems, Measurement, and Control 138(9), 2016 (arXiv 1902.00606).
- A. Heilmeier et al., "Minimum curvature trajectory planning and control for an autonomous race car", Vehicle
  System Dynamics 58(10), 2020 (online 2019). (the TUM baseline)
- L. Cardamone, D. Loiacono, P. L. Lanzi, A. P. Bardelli, "Searching for the optimal racing line using genetic
  algorithms", IEEE Conf. Computational Intelligence and Games (CIG), 2010.
- M. Botta, V. Gautieri, D. Loiacono, P. L. Lanzi, "Evolving the optimal racing line in a high-end racing game",
  IEEE CIG 2012.
- K. Deb, "An efficient constraint handling method for genetic algorithms", Computer Methods in Applied Mechanics
  and Engineering 186, 2000. K. Deb, R. B. Agrawal, "Simulated binary crossover for continuous search space",
  Complex Systems 9, 1995.

Check each reference against the paper itself before it goes into the report.
