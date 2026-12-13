#!/usr/bin/env python3
"""One figure per scenario from formula_line.py output: planned speed along the lap and grip use (friction ellipse)
for the TUM line, the GA line made for the car's speed rule, and the race-car GA line, all judged with the
race-car (friction-ellipse) model. Shows the race-car pattern: brake in a straight line, carry speed through the
hairpin, accelerate out as the steering unwinds.

  python3 plot_formula.py [--dir results_formula] [--map ...] [--path ...] [--tum ...]
"""
import argparse
from dataclasses import replace
from pathlib import Path

import numpy as np

from line import grip_use, score_polyline
from run_all import DEF_MAP, DEF_PATH, HERE, SCENARIOS
from track import build_track


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--dir', default=str(HERE / 'results_formula'))
    ap.add_argument('--map', default=str(DEF_MAP))
    ap.add_argument('--path', default=str(DEF_PATH))
    ap.add_argument('--tum', default=str(HERE / 'results/tum_mincurv_points.csv'))
    ap.add_argument('--max-dev', type=float, default=0.6)
    a = ap.parse_args()
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    d = Path(a.dir)
    track = build_track(a.map, a.path, max_dev=a.max_dev)
    tum = np.genfromtxt(a.tum, delimiter=',', names=True)
    tum_P = np.column_stack([tum['x'], tum['y']])
    for n, lim0 in SCENARIOS.items():
        f = d / f'ga_formula_{n}_points.npy'
        if not f.exists():
            continue
        lim = replace(lim0, gg=True)
        lines = [('TUM min curvature', tum_P, 'tab:orange')]
        if (d / f'ga_pprule_{n}_points.npy').exists():
            lines.append(('GA for the car\'s speed rule', np.load(d / f'ga_pprule_{n}_points.npy'), 'tab:gray'))
        lines.append(('race-car GA', np.load(f), 'tab:green'))
        fig, (a1, a2) = plt.subplots(2, 1, figsize=(12, 6.5), sharex=True)
        for lab, P, c in lines:
            s = score_polyline(track, P, lim)
            x = np.concatenate([[0], np.cumsum(s['seg'][:-1])])
            x = x / x[-1] * track.length                                     # same distance axis for every line
            a1.plot(x, s['v'], color=c, lw=1.6 if 'race' in lab else 1.1, label=f'{lab}: {s["lap"]:.2f} s')
            a2.plot(x, grip_use(s['v'], s['kappa'], s['seg'], lim), color=c, lw=1.6 if 'race' in lab else 1.1)
        from formula_line import corners
        for st, en, _, _ in corners(track):
            for ax in (a1, a2):
                ax.axvspan(st * track.ds, (en % track.n) * track.ds, color='0.92', zorder=0)
        a1.set_ylabel('planned speed m/s')
        a1.set_title(f'{n}: race-car model (friction ellipse: cornering and braking share one grip budget), v_max {lim.v_max}, a_lat {lim.a_lat}, accel '
                     f'{lim.a_accel}, brake {lim.a_brake} + {lim.a_brake_slope} v  (grey bands = hairpins)')
        a1.legend(fontsize=9)
        a2.set_ylabel('limit used (1 = at limit)')
        a2.set_xlabel('distance along the lap m')
        a2.set_ylim(0, 1.1)
        fig.tight_layout()
        fig.savefig(d / f'speed_{n}.png', dpi=110)
        plt.close(fig)
        print('wrote', d / f'speed_{n}.png')


if __name__ == '__main__':
    main()
