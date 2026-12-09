# 010 — Car-copy brake model: dead time + deceleration fitted to the four measured stops

Date: 9 Dec 2026 · Item: P12 / S6

## Context
The car-copy loop must stop the simulated car in the distance the real car needs. Measured brake command → rest (5 A): 0.16–0.17 m at 0.5, 0.25–0.28 m at 0.7, 0.44–0.45 m at 1.0 m/s (5 Dec), 0.69 m at 1.40 m/s (6 Dec, run 145249). The team's guard file uses a deceleration of 1.0 m/s² with 0.10 s reaction for its speed-dependent travel (`physical_path_guard.py`, 6 Dec).

## Options
1. One deceleration only (d = v²/2a): a = 0.76 m/s² fits 0.5 m/s, but then 1.0 m/s stops in 0.66 m (measured 0.445). No single a fits both.
2. The team's guard numbers (0.10 s + 1.0 m/s²): 0.175 m at 0.5 (ok), 0.60 m at 1.0 (measured 0.445), 1.12 m at 1.4 (measured 0.69). Safe for a guard, too long for a copy of the car.
3. Least-squares fit of d = v·t0 + v²/(2a) on the four stops: t0 0.27 s, a 3.06 m/s² → 0.175 / 0.267 / 0.431 / 0.695 m, max error 0.014 m.

## Decision
Option 3. The loop copies the car, so it uses the fit; the guard keeps its own, more cautious numbers.

## Why
It is the only option that matches all four measurements within 0.015 m. The split into "0.27 s nothing happens, then 3.06 m/s²" is a fit, not a measured profile (the team saw brake onset after 0.03–0.07 s); only the total distance is trusted. Re-fit when new brake runs are pushed (e.g. 6 Dec PP session).
