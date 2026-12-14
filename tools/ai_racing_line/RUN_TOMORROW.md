# 14 Dec evening: the MPC runs (4 runs, ~15 min)
```bash
cd ~/f1tenth_sim && git pull ~/Downloads/ai-ga-racing-line-v15.bundle ai/ga-racing-line && git push
source scripts/sim_env.zsh
python3 tools/ai_racing_line/tests/test_gym_tools.py      # ends with ALL GYM TOOL TESTS PASSED (now incl. the MPC node)
python3 tools/ai_racing_line/gym/run_gym_suite.py --car-repo ~/f1tenth_uj_car --only 'M-*'
```
| Run | What | Prediction (offline, exact Gym car model) |
|---|---|---|
| M-C-mpc | MPC on the 3 m/s formula line (like-for-like with PP's best, F-C-formula-line-comp-wb33 10.08 s / XTE 0.37) | clean, 9.90 s, XTE 0.07 m |
| M-F-mpc | MPC on the max-speed line (0.30 m from walls, top 6.6 m/s) | clean, 5.53 s, XTE 0.21 m |
| M-F-pp-comp-wb33 | PP (best settings) on that same line | stops, XTE > 0.4 m |
| M-G-mpc | stretch: top 7.5 m/s | DNF (XTE 0.66 m) |

Send `RESULTS.md`. To watch: https://app.foxglove.dev -> ws://localhost:8765 in one tab.

Report: AI project, Gym session · Written 13 Dec 2026 (night before the run)

# Running the full GA Gym suite (one command, ~45 min)

## 0. Once: get the code (laptop, `~/f1tenth_sim` = the sim repo + ROS workspace)
```bash
cd ~/f1tenth_sim && git checkout ai/ga-racing-line
git pull ~/Downloads/ai-ga-racing-line-v8.bundle ai/ga-racing-line && git push   # (or: git pull, once Claude can push)
# the car's Pure Pursuit (unchanged file) lives in the car repo, branch moatasem/real-car-tests
git -C ~/f1tenth_uj_car fetch && git -C ~/f1tenth_uj_car checkout moatasem/real-car-tests && git -C ~/f1tenth_uj_car pull
```
Close every terminal that still runs the Gym, the shim, PP or a logger (the suite refuses to start if it sees them).

## 1. Check (30 s, no ROS needed)
```bash
cd ~/f1tenth_sim && source scripts/sim_env.zsh
python3 tools/ai_racing_line/tests/test_gym_tools.py          # ends with: ALL GYM TOOL TESTS PASSED
python3 tools/ai_racing_line/gym/run_gym_suite.py --list      # the 15 runs and their predictions
```

## 2. One run first (3 min) — proves the chain on your laptop
```bash
python3 tools/ai_racing_line/gym/run_gym_suite.py --car-repo ~/f1tenth_uj_car --only G2-B-ga-nodelay
```
Expected: `-> finished: laps 7, flying ~22.3 s` (as on 12 Dec: 22.317 s). If not, send me
`~/ga_gym_results/<time>/G2-B-ga-nodelay/*.log`.

## 3. The whole suite (~45 min, nothing to touch)
```bash
python3 tools/ai_racing_line/gym/run_gym_suite.py --car-repo ~/f1tenth_uj_car
```
Each run: fresh Gym, car on its line, 7 laps (or stops by itself on a DNF: car stood still 8 s = PP stopped), all
nodes stopped, next run. No Foxglove tabs are opened; to watch, open https://app.foxglove.dev -> `ws://localhost:8765`
in ONE tab and keep it (it reconnects when the next run starts). Ctrl-C ends the suite cleanly; what is done is kept.

At the end it prints and writes `~/ga_gym_results/<time>/RESULTS.md`, `results.json`, `results.png`.
Send me `RESULTS.md` (or the whole folder).

## What the runs test (predictions written before the runs, from the offline closed-loop model)
| Runs | Question | Prediction |
|---|---|---|
| G2-B-* (1.5 m/s, technical, no delay / 0.26 s delay) | Is the GA line faster at the car's current race speed? | all clean; GA ~0.15 s faster |
| G2-C-*-nodelay (3 m/s) | Is the line drivable at 3 m/s by an ideal (undelayed) car? | clean |
| G2-C-*-delay (3 m/s, 0.26 s delay, PP default) | Does the real delay break open-loop lines? | **FAIL** for GA and TUM |
| G2-C-*-comp (+ PP `steer_delay_s` 0.25) | Does Moatasem's delay compensation fix them? | clean, GA faster |
| G3-C-dga-delay | Delay-aware GA line, delay, no compensation | **clean** (~15.7 s) — the paper's claim |
| G3-C-dga-comp | Delay-aware GA line with compensation | clean, about the same as GA |
| H-* (real hall map) | Same on the car's real track | clean; DGA at 3 m/s ~9.9 s |

A prediction that fails is a result, not a bug: write it down, do not tune the run until it passes.
The Gym has no tyre slip and no real delay of its own (the relay adds the measured 0.26 s): real-car runs decide.
