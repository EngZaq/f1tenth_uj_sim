#!/usr/bin/env python3
"""Closed-loop check of the race-car lines (formula_line.py output) BEFORE the Gym: our copy of the car's Pure
Pursuit drives each line on a kinematic car with the measured 0.26 s steering delay (closed_loop_check.run).

For each scenario and PP setting (no delay compensation = car default / steer_delay_s 0.25):
  TUM line, PP speed rule            (the standard method, how the car drives today)
  GA line, PP speed rule             (GA optimised for the car's speed rule)
  race-car GA line, PP speed rule    (only the new line; the car's own speed rule)
  race-car GA line, race-car speeds  (line + its friction-ellipse speed file: pp_sim_fast --speed-csv in the Gym)
Writes <dir>/closed_loop.json and prints a table. Same stop rules as the car: |XTE| 0.4 m, heading 35 deg.

  python3 closed_loop_formula.py [--dir results_formula] [--laps 3]
"""
import argparse
import json
from pathlib import Path

import numpy as np

from closed_loop_check import load_line, run
from run_all import DEF_MAP, HERE, SCENARIOS
from track import load_map


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dir', default=str(HERE / 'results_formula'))
    ap.add_argument('--map', default=str(DEF_MAP))
    ap.add_argument('--laps', type=int, default=3)
    a = ap.parse_args()
    d = Path(a.dir)
    gm = load_map(a.map)
    out = {}
    for n, lim in SCENARIOS.items():
        f = d / f'ga_formula_line_{n}.csv'
        if not f.exists():
            continue
        spd = np.genfromtxt(d / f'ga_formula_line_{n}_speed.csv', delimiter=',', names=True)['planned_speed_mps']
        cases = [('TUM, PP speeds', d / f'tum_line_{n}.csv', None),
                 ('GA (PP rule), PP speeds', d / f'ga_pprule_line_{n}.csv', None),
                 ('race-car GA, PP speeds', f, None),
                 ('race-car GA, race-car speeds', f, spd)]
        out[n] = {}
        print(f'\n== {n}: v_max {lim.v_max}, a_lat {lim.a_lat}; PP a_accel {lim.a_accel}, a_brake 1.5 (PP constant)')
        print(f'  {"line":32s} {"comp":>5s} {"planned":>8s} {"flying":>8s} {"XTE max":>8s} {"clear":>6s} stops')
        for comp in (0.0, 0.25):
            for lab, csv, sp in cases:
                if not Path(csv).exists():
                    continue
                r = run(load_line(str(csv)), gm, lim.v_max, lim.a_lat, lim.a_accel, 1.5, laps=a.laps,
                        comp_delay=comp, speeds=sp)
                out[n][f'{lab} | steer_delay_s {comp}'] = r
                print(f'  {lab:32s} {comp:5.2f} {r["planned_lap_s"]:8.3f} {str(r["flying_lap_s"]):>8s} '
                      f'{r["xte_max_m"]:8.3f} {r["clearance_min_m"]:6.3f} {"STOP" if r["would_stop"] else "-"}')
    (d / 'closed_loop.json').write_text(json.dumps(out, indent=1))


if __name__ == '__main__':
    main()
