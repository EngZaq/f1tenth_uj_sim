#!/usr/bin/env python3
"""Behaviour driver with static boxes on ANY race path from build_map.sh (21 Dec), in the car-copy loop.

Same loop as hose_oval_takeover.py (team guard + mux gate from F1TENTH_CAR_REPO, steering delay 0.15 s, 2 % beam
dropouts, low-visibility waiver on, FTG with the 13 Dec car parameters), but the track is the path CSV you give
(x, y, yaw, s, curvature, wall_left_m, wall_right_m) and the box spots are found on it:

  1. lane width = wall_left_m + wall_right_m along the path; box spots = the middle of every straight stretch
     (|curvature| <= --kappa-max over >= --min-len m) where the lane is >= --min-lane m everywhere.
  2. cases (obstacle_action planner = the car's default; decision 012):
       no_box              at --speeds-free (default 0.5, 1.0)
       box_free_<g>_<L|R>  box 0.25 m leaving g m free on the car's left / right of it (--gaps 0.8 0.6, --side),
                           at --speeds-box (default 0.5, 0.7)
       box_centred         box on the path, at 0.5
  Pass lines (written before the run): no contact; >= 0.10 m from the box where it passes; a stop (not a pass)
  for box_centred. A box case that stops instead of passing is STOPPED (safe, but the go-around did not happen).

  F1TENTH_CAR_REPO=~/f1tenth_uj_car python3 tools/behavior/track_box_run.py --path <maps_X/final/path/path_X.csv>
  ... --spots-only      # only print the lane widths and the box spots
"""
import argparse
import csv
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from car_copy_core import Box, Car, CarParams, Progress, World, closed_segments, run  # noqa: E402
from car_copy_run import BehaviorAdapter, plan_driver, team_code  # noqa: E402

FTG_BASE = dict(ftg_unknown_speed_mps=0.2, ftg_pursuit_max_dist_m=0.6, ftg_wall_push_m=1.0, ftg_wall_push_rad=0.35)
BOX_HALF = 0.125


def load_track(path):
    rows = list(csv.DictReader(open(path)))
    need = {'x', 'y', 'yaw', 's', 'curvature', 'wall_left_m', 'wall_right_m'}
    if not need <= set(rows[0]):
        raise SystemExit('%s: needs the columns %s' % (path, sorted(need)))
    f = lambda k: np.array([float(r[k]) for r in rows])
    xy, yaw = np.c_[f('x'), f('y')], f('yaw')
    wl, wr = f('wall_left_m'), f('wall_right_m')
    n = np.c_[-np.sin(yaw), np.cos(yaw)]
    return dict(xy=xy, yaw=yaw, s=f('s'), k=f('curvature'), wl=wl, wr=wr,
                left=xy + n * wl[:, None], right=xy - n * wr[:, None])


def box_spots(tr, kappa_max=0.25, min_len=1.5, min_lane=1.2):
    """-> list of (s_mid, lane_min, straight length) for straights with the lane >= min_lane all along"""
    ok = (np.abs(tr['k']) <= kappa_max) & (tr['wl'] + tr['wr'] >= min_lane)
    s, out, i, n = tr['s'], [], 0, len(ok)
    while i < n:
        if not ok[i]:
            i += 1
            continue
        j = i
        while j + 1 < n and ok[j + 1]:
            j += 1
        if s[j] - s[i] >= min_len:
            k = (i + j) // 2
            out.append((float(s[k]), float((tr['wl'] + tr['wr'])[i:j + 1].min()), float(s[j] - s[i])))
        i = j + 1
    return out


def place_box(tr, s_box, gap, side='auto'):
    """box leaving `gap` m free on `side` (left / right of the driving direction; auto = the side with more room);
    gap None = centred on the path"""
    i = int(np.argmin(np.abs(tr['s'] - s_box)))
    yaw, wl, wr = tr['yaw'][i], tr['wl'][i], tr['wr'][i]
    if side == 'auto':
        side = 'left' if wl >= wr else 'right'
    if gap is None:
        d = 0.0
    elif side == 'left':                 # free gap on the left of the box
        d = wl - gap - BOX_HALF
    else:
        d = -(wr - gap - BOX_HALF)
    x, y = tr['xy'][i]
    return Box(float(x - math.sin(yaw) * d), float(y + math.cos(yaw) * d)), d


def case(tr, v, boxes, delay=0.15, seed=0, laps=1.0, guard_travel=None, fallback='ftg', fault=None, node=None):
    xy, wl, wr = tr['xy'], tr['wl'], tr['wr']
    world = World(np.vstack([closed_segments(tr['left']), closed_segments(tr['right'])]), boxes=boxes,
                  dropout_rate=0.02, seed=seed)
    th = math.atan2(*(xy[1] - xy[0])[::-1])
    car = Car((float(xy[0, 0]), float(xy[0, 1]), th), CarParams(steer_delay_s=delay))
    prog = Progress(xy)
    Driver, guard, gate, _ = team_code()
    if guard_travel:                     # the MUX's check only (the driver keeps its own default pre-check)
        g0 = guard
        guard = lambda sc, v_, st, **kw: g0(sc, v_, st, lookahead_travel_m=guard_travel, **kw)
    from behavior_driver_core import BehaviorDriver, BehaviorDriverParams
    if node is not None:                 # 21 Dec: the car node's own build() and parameters (map room, steer share)
        import os
        sys.path.insert(0, os.path.join(os.environ['F1TENTH_CAR_REPO'], 'tools', 'real_car_tests'))
        import behavior_driver as bdn
        q = bdn.validate(dict(node, speed_mps=v, fallback_action=fallback))
        bd = bdn.build(q, xy[:, 0], xy[:, 1], closed=True)
    else:
        pa = plan_driver(xy, True, v, float(np.median(wl + wr)), car)
        pa.pd.p.latch_blocked = False
        bd = BehaviorDriver(pa.pd, Driver(dict(mode='ftg', speed_mps=v, **FTG_BASE)),
                            BehaviorDriverParams(obstacle_action='planner', fallback_action=fallback))
    amcl = ((lambda t: (0.50, 20.0, 0.1) if fault[0] <= t < fault[1] else (0.05, 1.0, 0.1)) if fault
            else (lambda t: (0.05, 1.0, 0.1)))
    drv = BehaviorAdapter(bd, car, amcl)
    goal = laps * prog.L
    r = run(drv, world, car, guard, gate, lambda c: prog.update(c.x, c.y) >= goal, t_max=goal / v + 40.0,
            low_visibility=True)
    return r, drv.states


def verdict(name, r):
    if name == 'box_centred':
        return 'PASS' if r.outcome != 'DONE' and r.outcome != 'CONTACT' else 'FAIL'
    if r.outcome == 'CONTACT':
        return 'FAIL'
    if r.outcome != 'DONE':
        return 'STOPPED' if name.startswith('box') else 'FAIL'   # stopped for a box with room: safe, not passed
    if name.startswith('box') and not (r.min_box_m >= 0.10):
        return 'FAIL'
    return 'PASS'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--path', required=True)
    ap.add_argument('--spots-only', action='store_true')
    ap.add_argument('--speeds-free', type=float, nargs='+', default=[0.5, 1.0])
    ap.add_argument('--speeds-box', type=float, nargs='+', default=[0.5, 0.7])
    ap.add_argument('--gaps', type=float, nargs='+', default=[0.8, 0.6])
    ap.add_argument('--kappa-max', type=float, default=0.25)
    ap.add_argument('--min-len', type=float, default=1.5)
    ap.add_argument('--min-lane', type=float, default=1.2)
    ap.add_argument('--side', choices=('auto', 'left', 'right', 'both'), default='both',
                    help='side of the box the car passes on (both = one row per side)')
    ap.add_argument('--guard-travel', type=float, default=None,
                    help="mux guard travel (m), e.g. 0.20 for brake_table at 0.5 m/s; default = the team default")
    ap.add_argument('--pose-faults', type=float, nargs='*', default=None, metavar='T0',
                    help='21 Dec: instead of the box cases, AMCL bad for 6 s from each T0 (s), no box, '
                         'fallback ftg vs stop, at --speeds-free')
    ap.add_argument('--map-yaml', default=None,
                    help="21 Dec: build the driver exactly as the car node does (behavior_driver.build: map room, "
                         "wall margin, steer_fraction, v_avoid 0.3), with this map")
    ap.add_argument('--steer-fraction', type=float, default=0.85)
    ap.add_argument('--start-back', type=float, default=None,
                    help='21 Dec: start the lap this many m before the box spot (else at the path start)')
    ap.add_argument('--spot', type=float, help='box at this s (m) instead of the widest straight')
    a = ap.parse_args()
    tr = load_track(a.path)
    node = None if a.map_yaml is None else dict(path_csv=a.path, map_yaml=a.map_yaml, steer_fraction=a.steer_fraction)
    if node:
        print('driver = car node build(): map %s, steer_fraction %.2f' % (a.map_yaml, a.steer_fraction))
    lane = tr['wl'] + tr['wr']
    print('path %s: %.1f m, %d points; lane min %.2f / median %.2f / max %.2f m' % (
        a.path, tr['s'][-1], len(lane), lane.min(), np.median(lane), lane.max()))
    spots = box_spots(tr, a.kappa_max, a.min_len, a.min_lane)
    print('box spots (straight, lane >= %.1f m over >= %.1f m):' % (a.min_lane, a.min_len))
    for s_mid, lmin, ln in spots:
        i = int(np.argmin(np.abs(tr['s'] - s_mid)))
        print('  s = %5.2f m  at x %.2f y %.2f  lane min %.2f m  straight %.1f m' % (s_mid, *tr['xy'][i], lmin, ln))
    if a.spots_only:
        return
    if a.pose_faults is not None:
        print('pose fault: AMCL std 0.50 m / 20 deg for 6 s (limits 0.20 m / 10 deg), no box')
        print('case                 v    fallback outcome      t[s]  wall_m  states')
        for t0 in a.pose_faults:
            for v in a.speeds_free:
                for fb in ('ftg', 'stop'):
                    r, st = case(tr, v, [], guard_travel=a.guard_travel, fallback=fb, fault=(t0, t0 + 6.0), node=node)
                    print('pose_lost@%-5.1f       %.1f  %-7s  %-11s %5.1f  %.3f  %s%s' % (
                        t0, v, fb, r.outcome, r.t, r.min_wall_m, ' > '.join('%s@%.1f' % (x, t) for t, x in st),
                        ('  (%s)' % r.reason) if r.outcome != 'DONE' else ''))
        return
    if a.spot is None and not spots:
        raise SystemExit('no straight with the lane >= %.1f m: no box test on this track (or lower --min-lane)'
                         % a.min_lane)
    s_box = a.spot if a.spot is not None else max(spots, key=lambda t: t[1])[0]
    if a.start_back is not None:                     # roll the closed path so the lap starts start_back m before the box
        L = float(tr['s'][-1])
        i0 = int(np.argmin(np.abs(tr['s'] - ((s_box - a.start_back) % L))))
        for k in ('xy', 'yaw', 'k', 'wl', 'wr', 'left', 'right'):
            tr[k] = np.roll(tr[k], -i0, axis=0)
        tr['s'] = np.r_[0.0, np.cumsum(np.hypot(*np.diff(tr['xy'], axis=0).T))]
        s_box = float(a.start_back)
        print('lap starts %.1f m before the box' % a.start_back)
    print('box at s = %.2f m' % s_box)
    print('case            v    outcome      t[s]  wall_m  box_m  verdict  states')
    rows = [('no_box', v, None) for v in a.speeds_free]
    sides = ('left', 'right') if a.side == 'both' else (a.side,)
    rows += [('box_free_%.1f_%s' % (g, sd[0].upper()), v, (g, sd)) for g in a.gaps for sd in sides for v in a.speeds_box]
    rows += [('box_centred', 0.5, 'c')]
    fails = stops = 0
    for name, v, g in rows:
        boxes = [] if g is None else [place_box(tr, s_box, None) [0] if g == 'c' else place_box(tr, s_box, *g)[0]]
        r, st = case(tr, v, boxes, guard_travel=a.guard_travel, fallback='stop' if node else 'ftg', node=node)
        vd = verdict(name, r)
        fails += vd == 'FAIL'
        stops += vd == 'STOPPED'
        box = '%.3f' % r.min_box_m if math.isfinite(r.min_box_m) else '  -  '
        print('%-15s %.1f  %-11s %5.1f  %.3f  %s  %-7s  %s%s' % (
            name, v, r.outcome, r.t, r.min_wall_m, box, vd, ' > '.join('%s@%.1f' % (x, t) for t, x in st),
            ('  (%s)' % r.reason) if r.outcome != 'DONE' else ''))
    print('%s: %d case(s) failed (contact, too close, or stuck with no box); %d box case(s) stopped instead of passing'
          % ('PASS' if not fails else 'FAIL', fails, stops))


if __name__ == '__main__':
    main()
