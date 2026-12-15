#!/usr/bin/env python3
"""Sim test worlds (M0 task 0.1, 15 Dec): narrow AND wide tracks for every module, in the car-copy loop.

Why: up to 13 Dec every sim test used 1.1 m lanes, so the wide-lane failure of FTG on the circle track
(results/ftg-wide-track-20261213.md) was first seen on the car. From now on a module passes on ALL worlds here
before it goes to the car.

Worlds: a track shaped like the 13 Dec circle track (an island of about 3.0 x 1.4 m, corners R 0.6 m), driven
counter-clockwise, with lanes 1.1 / 1.5 / 2.0 / 2.5 m; the 2.0 m lane with two boxes; a 2.5 m "room" whose outer
wall has two openings into 1.2 m deep pockets (the 13 Dec runs aimed into such pockets). NOT the real track (no map
of it exists yet, Q7): sizes only.

The loop (car_copy_core.run) uses the team's real Driver, swept_path_guard and auto_path_gate from the car repo
(F1TENTH_CAR_REPO), the measured brakes and steering delay, and 2 % silent beams.

  python3 tools/behavior/sim_worlds.py --quick                  # FTG base / min_free 1.6 / deep aim, 0.7 m/s
  python3 tools/behavior/sim_worlds.py --set ftg_min_free_m=1.6 # one setting, all worlds
"""
import argparse
import math
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from car_copy_core import (Box, Car, CarParams, Progress, World, closed_segments,  # noqa: E402
                           polyline_offset, rounded_rect, run, start_pose)

ISLAND_W, ISLAND_H, ISLAND_R = 3.0, 1.4, 0.6     # m, inner island of the 13 Dec circle track (photo, approx.)


@dataclass
class WorldSpec:
    name: str
    lane: float
    centre: np.ndarray        # closed centreline (N, 2), driving order (counter-clockwise)
    walls: np.ndarray         # (M, 4) segments
    boxes: tuple = ()         # car_copy_core.Box arguments: (x, y)


def circle_centre(lane, step=0.05):
    """Counter-clockwise centreline of a lane of width `lane` around the island: a rounded rectangle whose
    corners have radius ISLAND_R + lane / 2 (the island corner radius plus half the lane)."""
    r = ISLAND_R + lane / 2
    W, H = ISLAND_W + lane, ISLAND_H + lane
    return rounded_rect(W=W, H=H, radii=(r, r, r, r), clockwise=False, step=step)


def outer_with_pockets(centre, lane, pockets=(), depth=1.2):
    """Outer wall of the lane (to the right of a counter-clockwise lap). `pockets` = (start, end) fractions of the
    lap where the wall steps back by `depth` m: an opening into a recess, with side walls where it steps."""
    n = len(centre)
    off = np.full(n, -lane / 2)
    frac = np.arange(n) / n
    for a, b in pockets:
        off[(frac >= a) & (frac < b)] -= depth
    # polyline_offset with a per-point offset: shift each point along its own normal
    nxt, prv = np.roll(centre, -1, axis=0), np.roll(centre, 1, axis=0)
    tan = nxt - prv
    tan /= np.hypot(tan[:, 0], tan[:, 1])[:, None]
    nrm = np.c_[-tan[:, 1], tan[:, 0]]
    return centre + off[:, None] * nrm


def make_world(name, lane, boxes=(), pockets=()):
    centre = circle_centre(lane)
    inner = polyline_offset(centre, +lane / 2)                 # island on the left of a counter-clockwise lap
    outer = outer_with_pockets(centre, lane, pockets)
    walls = np.vstack([closed_segments(inner), closed_segments(outer)])
    return WorldSpec(name, lane, centre, walls, tuple(boxes))


def box_on_lane(centre, lane, frac, side):
    """(x, y) of a 0.25 m box at `frac` of the lap, `side` in [-1, 1] of the half lane (+ = left)."""
    i = int(frac * len(centre)) % len(centre)
    p, q = centre[i], centre[(i + 1) % len(centre)]
    t = (q - p) / np.hypot(*(q - p))
    nrm = np.array([-t[1], t[0]])
    xy = p + side * (lane / 2 - 0.25) * nrm
    return float(xy[0]), float(xy[1])


def world_set():
    """The standard test worlds, narrow to wide."""
    ws = [make_world('lane 1.1 m', 1.1), make_world('lane 1.5 m', 1.5), make_world('lane 2.0 m', 2.0),
          make_world('lane 2.5 m', 2.5)]
    c = circle_centre(2.0)
    ws.append(make_world('lane 2.0 m + 2 boxes', 2.0,
                         boxes=[box_on_lane(c, 2.0, 0.30, -0.4), box_on_lane(c, 2.0, 0.72, +0.4)]))
    ws.append(make_world('room 2.5 m, 2 pockets', 2.5, pockets=((0.10, 0.20), (0.55, 0.62))))
    return ws


def steer_wiggle(steer, hz=20.0, window_s=2.0):
    """Std (rad) of the steering after removing its moving average over window_s: the back-and-forth part.
    The ends (half a window) are left out. < 2 windows of data -> nan."""
    s = np.asarray(steer, dtype=float)
    k = int(round(window_s * hz))
    if k < 2 or s.size < 2 * k:
        return float('nan')
    base = np.convolve(s, np.ones(k) / k, mode='same')
    return float(np.std((s - base)[k // 2:-(k // 2)]))


def run_world(spec, Driver, guard, gate, params, v=0.7, laps=1.0, delay=0.15, dropout=0.02, seed=0, lowvis=True):
    """One closed-loop run of the team Driver(params) on a world. -> dict for the table."""
    world = World(spec.walls, boxes=[Box(x, y) for x, y in spec.boxes], dropout_rate=dropout, seed=seed)
    car = Car(start_pose(spec.centre), CarParams(steer_delay_s=delay))
    prog = Progress(spec.centre)
    drv = Driver(dict(dict(mode='ftg', speed_mps=v), **params))
    r = run(drv, world, car, guard, gate, lambda c: prog.update(c.x, c.y) >= laps * prog.L,
            t_max=laps * prog.L / 0.2 + 20.0,       # silent beams cap the speed at 0.2 m/s (as on 13 Dec)
            low_visibility=lowvis, log_every=5)
    steer = [row[4] for row in r.log]                          # car.wheel at every control tick
    return dict(world=spec.name, outcome=r.outcome, reason=r.reason or '', t=r.t,
                laps=round(prog.s / prog.L, 2), wall_m=round(r.min_wall_m, 3),
                box_m=round(r.min_box_m, 3) if math.isfinite(r.min_box_m) else None,
                wiggle_rad=round(steer_wiggle(steer), 3))


SETTINGS = {
    'base (13 Dec)': dict(ftg_unknown_speed_mps=0.2, ftg_pursuit_max_dist_m=0.6, ftg_wall_push_m=1.0,
                          ftg_wall_push_rad=0.35),
}
SETTINGS['Fix 1 min_free 1.6'] = dict(SETTINGS['base (13 Dec)'], ftg_min_free_m=1.6)
SETTINGS['Fix 2 deep 0.7 + 3 m'] = dict(SETTINGS['base (13 Dec)'], ftg_aim_deep_frac=0.7, ftg_max_range_m=3.0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--car-repo')
    ap.add_argument('--quick', action='store_true', help='1 lap at 0.7 m/s, the three FTG settings')
    ap.add_argument('--speed', type=float, default=0.7)
    ap.add_argument('--laps', type=float, default=1.0)
    ap.add_argument('--set', action='append', metavar='K=V', help='one driver setting instead of the three')
    a = ap.parse_args()
    from car_copy_run import team_code
    Driver, guard, gate, _ = team_code(a.car_repo)
    sets = SETTINGS
    if a.set:
        p = dict(SETTINGS['base (13 Dec)'])
        for kv in a.set:
            k, v = kv.split('=', 1)
            p[k] = float(v) if v.replace('.', '', 1).lstrip('-').isdigit() else v
        sets = {'custom': p}
    print('wall / box = closest the car body came (m); wall > 1.0 = never closer than 1 m; wiggle = steering std '
          'after removing its 2 s average (rad)')
    print('%-22s %-24s %-11s %6s %5s %6s %6s %7s  %s' % ('setting', 'world', 'outcome', 't s', 'laps', 'wall', 'box',
                                                         'wiggle', 'reason'))
    for sname, p in sets.items():
        for spec in world_set():
            r = run_world(spec, Driver, guard, gate, p, v=a.speed, laps=a.laps)
            print('%-22s %-24s %-11s %6.1f %5.2f %6.3f %6s %7.3f  %s' % (
                sname, r['world'], r['outcome'], r['t'], r['laps'], min(r['wall_m'], 9.999),
                '-' if r['box_m'] is None else '%.3f' % r['box_m'], r['wiggle_rad'], r['reason']), flush=True)


if __name__ == '__main__':
    main()
