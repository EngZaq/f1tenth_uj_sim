#!/usr/bin/env python3
"""15 Dec hose track in the car-copy loop: race on the path, a box on it, the planner or FTG handles it.

World = the real 15 Dec track: walls from the racing path built on the car's map (path_20261215.csv, with the
measured wall distance on each side of every point). Driver = our behaviour driver (planner + the team's FTG +
the FSM) with the team's guard and mux gate (car repo, F1TENTH_CAR_REPO).

  obstacle_action planner : the planner shifts around the box or stops (default)
  obstacle_action ftg     : the box hands the car to FTG at once; the planner takes back over after it
  hybrid                  : the planner goes around when there is room; FTG takes over only when the planner is
                            blocked (blocked_action ftg, after blocked_time 1.0 s)

  python3 tools/behavior/hose_oval_takeover.py            # table: case x speed x action
  python3 tools/behavior/hose_oval_takeover.py --quick    # 0.5 m/s only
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

PATH = HERE.parents[1] / 'data/behavior/maps_20261215/path_20261215.csv'
FTG_BASE = dict(ftg_unknown_speed_mps=0.2, ftg_pursuit_max_dist_m=0.6, ftg_wall_push_m=1.0, ftg_wall_push_rad=0.35)


def load_track(path=PATH):
    """-> (centre (N, 2), left wall (N, 2), right wall (N, 2), s (N,)). Left = + normal of the driving direction."""
    rows = list(csv.DictReader(open(path)))
    xy = np.array([(float(r['x']), float(r['y'])) for r in rows])
    yaw = np.array([float(r['yaw']) for r in rows])
    wl = np.array([float(r['wall_left_m']) for r in rows])
    wr = np.array([float(r['wall_right_m']) for r in rows])
    n = np.c_[-np.sin(yaw), np.cos(yaw)]
    return xy, xy + n * wl[:, None], xy - n * wr[:, None], np.array([float(r['s']) for r in rows]), wl, wr


def box_on_path(s_box, d_box, track):
    xy, _, _, s, _, _ = track
    i = int(np.argmin(np.abs(s - s_box)))
    yaw = math.atan2(*(xy[(i + 1) % len(xy)] - xy[i])[::-1])
    return Box(float(xy[i, 0] - math.sin(yaw) * d_box), float(xy[i, 1] + math.cos(yaw) * d_box))


def case(name, v, action, delay=0.15, seed=0, laps=1.0):
    track = load_track()
    xy, left, right, s, wl, wr = track
    boxes = []
    if name != 'no_box':
        i = int(np.argmin(np.abs(s - 4.4)))                # opposite the start, on the far side of the ring
        lane = wl[i] + wr[i]
        d = 0.0 if name == 'box_centred' else (wl[i] - 0.70 - 0.125 if name == 'box_gap_0.70_right' else None)
        boxes = [box_on_path(4.4, d, track)]
    world = World(np.vstack([closed_segments(left), closed_segments(right)]), boxes=boxes, dropout_rate=0.02,
                  seed=seed)
    th = math.atan2(*(xy[1] - xy[0])[::-1])
    car = Car((float(xy[0, 0]), float(xy[0, 1]), th), CarParams(steer_delay_s=delay))
    prog = Progress(xy)
    Driver, guard, gate, _ = team_code()
    from behavior_driver_core import BehaviorDriver, BehaviorDriverParams
    pa = plan_driver(xy, True, v, float(np.median(wl + wr)), car)
    pa.pd.p.latch_blocked = False
    from behavior_core import FsmParams
    bp = (BehaviorDriverParams(obstacle_action='planner', blocked_action='ftg', fsm=FsmParams(blocked_time=1.0))
          if action == 'hybrid' else BehaviorDriverParams(obstacle_action=action))
    bd = BehaviorDriver(pa.pd, Driver(dict(mode='ftg', speed_mps=v, **FTG_BASE)), bp)
    drv = BehaviorAdapter(bd, car)
    goal = laps * prog.L
    r = run(drv, world, car, guard, gate, lambda c: prog.update(c.x, c.y) >= goal, t_max=goal / v + 40.0,
            low_visibility=True)
    return r, drv.states, (lane if boxes else None)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--quick', action='store_true')
    a = ap.parse_args()
    speeds = (0.5,) if a.quick else (0.5, 0.7)
    print('case                v    action   outcome      t[s]  wall_m  box_m  states')
    for name in ('no_box', 'box_centred', 'box_gap_0.70_right'):
        for v in speeds:
            for action in ('planner', 'ftg', 'hybrid'):
                r, st, lane = case(name, v, action)
                box = '%.3f' % r.min_box_m if math.isfinite(r.min_box_m) else '  -  '
                states = ' > '.join('%s@%.1f' % (x, t) for t, x in st)
                print('%-19s %.1f  %-7s  %-11s %5.1f  %.3f  %s  %s%s' % (
                    name, v, action, r.outcome, r.t, r.min_wall_m, box, states,
                    ('  (%s)' % r.reason) if r.outcome != 'DONE' else ''))


if __name__ == '__main__':
    main()
