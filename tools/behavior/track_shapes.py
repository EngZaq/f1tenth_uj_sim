#!/usr/bin/env python3
"""Hose track shapes for the car (15 Dec) and FTG on each in the car-copy loop (team Driver mode ftg, team guard
and mux gate). Shapes are centrelines driven counter-clockwise (left turns, like 15 Dec), lane width per shape.

  ring        the real 15 Dec track (walls from the car's map path, measured wall distances)
  stadium     long oval: two 2.0 m straights, bends R 1.2 m, lane 1.2 m  (longer straights for 1.0 m/s)
  stadium_cw  the same hoses driven clockwise: right turns (the smaller steering lock, 0.315 rad)
Boxes go on a stadium straight: against a hose a 0.25 m box leaves 0.95 m (go around); centred it leaves 0.48 m each
side (stop). Not proposed: a kidney (one inward bend needs > 30 m of hose for bends of R >= 1.1 m) and a widened box
zone (its steps leave pockets at the corners, where FTG fails, and a 2 m straight is too short to see a box early).

  python3 tools/behavior/track_shapes.py figure OUT.png     # the shapes with sizes and hose length
  python3 tools/behavior/track_shapes.py ftg [--quick]       # FTG laps: shape x speed x steering delay
"""
import argparse
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from car_copy_core import Car, CarParams, Progress, World, closed_segments, polyline_offset, rounded_rect, run  # noqa
from hose_oval_takeover import FTG_BASE, load_track  # noqa: E402

LANE = {'stadium': 1.2, 'stadium_cw': 1.2}


def resample(pts, step=0.05):
    pts = np.asarray(pts, float)
    c = np.vstack([pts, pts[:1]])
    seg = np.hypot(*np.diff(c, axis=0).T)
    s = np.concatenate([[0], np.cumsum(seg)])
    t = np.arange(0, s[-1], step)
    return np.c_[np.interp(t, s, c[:, 0]), np.interp(t, s, c[:, 1])]


def smooth_closed(pts, n=15):
    k = np.ones(n) / n
    ext = np.vstack([pts[-n:], pts, pts[:n]])
    return np.c_[np.convolve(ext[:, 0], k, 'same'), np.convolve(ext[:, 1], k, 'same')][n:-n]


def stadium(L=2.0, R=1.2):
    return rounded_rect(W=L + 2 * R, H=2 * R, radii=(R, R, R, R), clockwise=False)


def kidney(a=2.6, b=1.75, dent=0.55, width=0.55):
    """Ellipse a x b (half axes, centreline) with the top side pushed in by `dent` m around the top (a right-hand,
    inward bend in a counter-clockwise lap)."""
    th = np.linspace(0, 2 * np.pi, 720, endpoint=False)
    x, y = a * np.cos(th), b * np.sin(th)
    y = y - dent * np.exp(-((th - np.pi / 2) / width) ** 2)
    return resample(smooth_closed(np.c_[x, y]))


def curvature(c):
    c = np.vstack([c[-1:], c, c[:1]])
    d1, d2 = (c[2:] - c[:-2]) / 2, c[2:] - 2 * c[1:-1] + c[:-2]
    step = np.hypot(*d1.T)
    return (d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0]) / step ** 3


def world_of(name):
    """-> (centre, left wall, right wall, lane label)"""
    if name == 'ring':
        xy, left, right, _, wl, wr = load_track()
        return xy, left, right, 'measured, median %.2f m' % np.median(wl + wr)
    c = stadium()
    w = LANE[name]
    if name == 'stadium_cw':
        c = c[::-1].copy()
    left, right = polyline_offset(c, +w / 2), polyline_offset(c, -w / 2)
    return c, left, right, '%.2f m' % w


def length(p):
    c = np.vstack([p, p[:1]])
    return float(np.hypot(*np.diff(c, axis=0).T).sum())


def figure(out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(1, 3, figsize=(13, 4.6), dpi=150)
    for ax, name in zip(axs, ('ring', 'stadium', 'stadium_cw')):
        c, l, r, lane = world_of(name)
        k = curvature(c)
        allp = np.vstack([l, r])
        w, h = np.ptp(allp[:, 0]), np.ptp(allp[:, 1])
        hose = length(l) + length(r)
        for wall in (l, r):
            ax.plot(*np.vstack([wall, wall[:1]]).T, color='#52514e', lw=6, solid_capstyle='round', alpha=0.85)
        ax.plot(*np.vstack([c, c[:1]]).T, color='#2a78d6', lw=1.2, ls='--')
        ax.annotate('', xy=c[12], xytext=c[0], arrowprops=dict(arrowstyle='->', color='#2a78d6', lw=1.5))
        ax.set_aspect('equal'); ax.grid(color='#e4e3df', lw=0.5); ax.tick_params(labelsize=7)
        title = {'ring': 'A  Ring (15 Dec, built)', 'stadium': 'B  Stadium, counter-clockwise (speed, boxes)',
                 'stadium_cw': 'C  Same stadium, clockwise (right turns)'}
        ax.set_title(title[name], fontsize=11, loc='left')
        ax.text(0.02, -0.16, 'outer %.1f x %.1f m | lane %s\nlap %.1f m | tightest bend R %.2f m (%s)\nhose needed %.1f m'
                % (w, h, lane, length(c), 1 / np.abs(k).max(), 'right' if k[np.argmax(np.abs(k))] < 0 else 'left', hose),
                transform=ax.transAxes, fontsize=8.5, va='top', color='#0b0b0b')
    plt.tight_layout(); plt.savefig(out, bbox_inches='tight')


def ftg_laps(name, v, delay, laps=2.0, seed=0, t_extra=30.0):
    from car_copy_run import team_code
    Driver, guard, gate, _ = team_code()
    c, l, r, _ = world_of(name)
    world = World(np.vstack([closed_segments(l), closed_segments(r)]), dropout_rate=0.02, seed=seed)
    th = math.atan2(*(c[1] - c[0])[::-1])
    car = Car((float(c[0, 0]), float(c[0, 1]), th), CarParams(steer_delay_s=delay))
    prog = Progress(c)
    drv = Driver(dict(mode='ftg', speed_mps=v, **FTG_BASE))
    goal = laps * prog.L
    res = run(drv, world, car, guard, gate, lambda cc: prog.update(cc.x, cc.y) >= goal, t_max=goal / v + t_extra,
              low_visibility=True)
    return res, prog.s / prog.L


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('what', choices=('figure', 'ftg'))
    ap.add_argument('out', nargs='?', default='track_shapes.png')
    ap.add_argument('--quick', action='store_true')
    a = ap.parse_args()
    if a.what == 'figure':
        figure(a.out)
        return
    speeds = (0.5, 1.0) if a.quick else (0.5, 0.7, 1.0)
    delays = (0.15,) if a.quick else (0.15, 0.25)
    print('shape    v    delay  outcome      laps   t[s]  wall_m  v_max  reason')
    for name in ('ring', 'stadium', 'stadium_cw'):
        for v in speeds:
            for d in delays:
                r, done = ftg_laps(name, v, d)
                print('%-8s %.1f  %.2f   %-11s %5.2f  %5.1f  %.3f   %.2f   %s' % (
                    name, v, d, r.outcome, min(done, 2.0), r.t, r.min_wall_m, r.v_max, r.reason or ''))


if __name__ == '__main__':
    main()
