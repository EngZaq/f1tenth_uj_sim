#!/usr/bin/env python3
"""Hairpin study (17 Dec, track v3): how tight a hairpin can the UJ car drive, with PP and with the MPC?

Synthetic stadium (two 5 m straights, two LEFT hairpins of line radius R, walls at +/- W/2 from the line), CarSim
(saturating tyres, measured steering chain, left lock 0.349 rad = 0.71 m radius at wheelbase 0.26), 0.15 s command ->
wheel dead time + 0.11 s servo lag. Prints, per hairpin radius: PP and MPC at 0.5 and 1.0 m/s, nominal car and the
car with a steering offset that eats left lock (-0.03 rad), ok / DNF, max XTE, min wall clearance of the body.
SIMULATION ONLY.  python3 hairpin_study.py [--W 0.9]"""
import argparse
import math
import numpy as np
from scipy import ndimage
from mpc import CarSim, Line, PurePursuit, car_mpc, run_car  # noqa: F401
from mpc_core import Path as LinePath
from track import GridMap


def stadium(R, Ls=5.0, ds=0.02):
    pts = []
    n = int(Ls / ds)
    for i in range(n):                                   # bottom straight, +x
        pts.append((i * ds, -R, 0.0, 0.0))
    m = int(math.pi * R / ds)
    for i in range(m):                                   # east hairpin, left
        a = -math.pi / 2 + math.pi * i / m
        pts.append((Ls + R * math.cos(a), R * math.sin(a), a + math.pi / 2, 1.0 / R))
    for i in range(n):                                   # top straight, -x
        pts.append((Ls - i * ds, R, math.pi, 0.0))
    for i in range(m):                                   # west hairpin, left
        a = math.pi / 2 + math.pi * i / m
        pts.append((R * math.cos(a), R * math.sin(a), a + math.pi / 2, 1.0 / R))
    a = np.array(pts)
    yaw = np.unwrap(a[:, 2])
    return a[:, 0], a[:, 1], (yaw + math.pi) % (2 * math.pi) - math.pi, a[:, 3]


def grid(x, y, W, res=0.02):
    pad = W + 1.0
    ox, oy = x.min() - pad, y.min() - pad
    nx, ny = int((x.max() + pad - ox) / res), int((y.max() + pad - oy) / res)
    free = np.zeros((ny, nx), bool)
    cols = ((x - ox) / res).astype(int)
    rows = (ny - 1) - ((y - oy) / res).astype(int)
    line = np.zeros_like(free)
    line[rows, cols] = True
    d = ndimage.distance_transform_edt(~line) * res
    occ = d > W / 2                                       # everything farther than W/2 from the line is wall
    return GridMap(occ, res, ox, oy, ndimage.distance_transform_edt(~occ) * res)


class SynLine(LinePath):
    def __init__(self, x, y, yaw, k):
        super().__init__(x, y, yaw, k, None)

    def profile_pp(self, v):
        self.v = np.full(len(self.x), v)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--W', type=float, default=0.9, help='lane width [m] (0.9 = 0.45 m clearance each side)')
    a = ap.parse_args()
    cars = [('nominal', dict()), ('offset -0.03 rad (less left lock)', dict(offset=-0.03, play=0.03)),
            ('13 Dec defects (gain 1.15, play, +0.03)', dict(gain=1.15, play=0.03, offset=0.03))]
    print('lane %.2f m; per cell: ok/DNF, max XTE m, min body-wall clearance m' % a.W)
    for cname, ck in cars:
        print('\n' + cname)
        print('  R line  lock%%  | %-22s %-22s | %-22s %-22s' % ('PP 0.5', 'MPC 0.5', 'PP 1.0', 'MPC 1.0'))
        for R in (0.65, 0.70, 0.75, 0.80, 0.85, 0.90, 1.00, 1.10):
            x, y, yaw, k = stadium(R)
            gm = grid(x, y, a.W)
            cells = []
            for v in (0.5, 1.0):
                for kind in ('pp', 'mpc'):
                    ln = SynLine(x, y, yaw, k)
                    ln.profile_pp(v)
                    c = PurePursuit(ln, wheelbase=0.26) if kind == 'pp' else car_mpc(ln)
                    r = run_car(ln, c, gm, laps=3, **ck)
                    cells.append('%-3s %.2f %.2f' % ('ok' if r['ok'] else 'DNF', r['xmax'], r['clr']))
            lock = math.atan(0.26 / R) / 0.349 * 100
            print('  %.2f   %4.0f   | %-22s %-22s | %-22s %-22s' % (R, lock, *cells), flush=True)


if __name__ == '__main__':
    main()
