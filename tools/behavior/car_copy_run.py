#!/usr/bin/env python3
"""Car-copy runs (P12, S6): the team's real driver and mux guard in the car_copy_core loop.

Needs the car repo (F1TENTH_CAR_REPO, default ~/f1tenth_uj_car) on branch ahmad/ftg-mode (mode ftg).

  python3 tools/behavior/car_copy_run.py laps            # track: wall / ftg x 0.3-1.0 m/s x delay 0.15 / 0.35 s
  python3 tools/behavior/car_copy_run.py popup           # sudden box: appear distance x speed x lane, both modes
  python3 tools/behavior/car_copy_run.py laps --quick    # fewer rows (about a minute)
  python3 tools/behavior/car_copy_run.py planner         # N3c planner driver (S7): laps + sudden box
  python3 tools/behavior/car_copy_run.py behavior        # F16c behaviour driver (S8/S9): scenarios with faults

Output: one line per run, then a summary. Pass criteria are written in docs/behavior/results/car-copy-loop.md
before the numbers.
"""
import argparse
import math
import os
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from car_copy_core import (Box, Car, CarParams, Progress, corridor_world, rounded_rect,  # noqa: E402
                           run, start_pose, stop_distance, track_world)


def team_code(car_repo=None):
    """-> (Driver class, swept_path_guard, auto_path_gate, reactive_driver module) imported from the car repo."""
    repo = Path(car_repo or os.environ.get('F1TENTH_CAR_REPO', '~/f1tenth_uj_car')).expanduser()
    for sub in ('tools/real_car_tests', 'src/f1tenth_bringup/scripts'):
        sys.path.insert(0, str(repo / sub))
    import reactive_driver as rd                       # noqa: E402
    import physical_drive_mux as mux                   # noqa: E402
    return rd.Driver, rd.swept_path_guard, mux.auto_path_gate, rd


class PlanAdapter:
    """N3c PlanDriver in the car-copy loop: the pose at the scan stamp comes with the scan, the pose now from the
    car (exact: no AMCL error here). Not publishing = the mux's command TTL runs out = STOP latched (as on the car)."""

    def __init__(self, pd, car):
        self.pd, self.car = pd, car

    def decide(self, scan, now, mux_mode=None):
        out = self.pd.step(scan, scan.pose, self.car.pose, self.car.v, now, mux_mode)
        if not out['publish']:
            return dict(speed=0.0, steer=0.0, latch='NOT_PUBLISHING_' + str(out['reason']), selection=None)
        return dict(speed=out['speed'], steer=out['steer'], latch=out['latch'], selection=out.get('selection'),
                    state=out['state'])


class BehaviorAdapter:
    """F16c BehaviorDriver in the car-copy loop. amcl(t) -> (std_xy, std_yaw_deg, amcl_age): the AMCL quality the
    driver sees (the pose itself is exact here; a fault raises std above the limits)."""

    def __init__(self, bd, car, amcl=lambda t: (0.05, 1.0, 0.1)):
        self.bd, self.car, self.amcl = bd, car, amcl
        self.states = []

    def decide(self, scan, now, mux_mode=None):
        sxy, syaw, age = self.amcl(now)
        out = self.bd.step(scan, scan.stamp, scan.pose, self.car.pose, self.car.v, now, mux_mode,
                           std_xy=sxy, std_yaw_deg=syaw, amcl_age=age)
        if not self.states or self.states[-1][1] != out['state']:
            self.states.append((round(now, 2), out['state']))
        return dict(speed=out['speed'], steer=out['steer'], latch=out['latch'], selection=out.get('source'))


def behavior_driver(path_xy, closed, v, lane, car, blocked_action='stop', amcl=None, car_repo=None):
    """BehaviorDriver = PlanDriver (latch_blocked False) + the team's Driver in mode ftg + the FSM."""
    from behavior_driver_core import BehaviorDriver, BehaviorDriverParams
    Driver, _, _, _ = team_code(car_repo)
    pa = plan_driver(path_xy, closed, v, lane, car, car_repo)
    pa.pd.p.latch_blocked = False
    bd = BehaviorDriver(pa.pd, Driver(dict(mode='ftg', speed_mps=v)), BehaviorDriverParams(blocked_action=blocked_action))
    return BehaviorAdapter(bd, car, amcl) if amcl else BehaviorAdapter(bd, car)


def behavior_scenario(guard, gate, name, v=0.5, delay=0.15, lowvis=True, dropout=0.02, seed=0):
    """Named scenarios (S9 faults). -> (RunResult, states, Progress or None)."""
    import numpy as np
    if name in ('lap', 'pose_lost', 'box_wait', 'box_ftg'):
        centre = rounded_rect()
        boxes = []
        if name in ('box_wait', 'box_ftg'):
            bx, by = centre[100]                      # 5 m along the first straight, centred
            boxes = [Box(float(bx), float(by), gone_after=30.0)]
        world = track_world(centre, lane=1.1, dropout_rate=dropout, seed=seed, boxes=boxes)
        car = Car(start_pose(centre), CarParams(steer_delay_s=delay))
        prog = Progress(centre)
        amcl = (lambda t: (0.50, 20.0, 0.1) if 12.0 <= t < 18.0 else (0.05, 1.0, 0.1)) if name == 'pose_lost' else None
        drv = behavior_driver(centre, True, v, 1.1, car, 'ftg' if name == 'box_ftg' else 'stop', amcl)
        r = run(drv, world, car, guard, gate, lambda c: prog.update(c.x, c.y) >= prog.L, t_max=prog.L / v + 60.0,
                low_visibility=lowvis)
        return r, drv.states, prog
    if name == 'box_avoid':
        world = corridor_world(length=12.0, lane=2.2, dropout_rate=dropout, seed=seed, boxes=[Box(5.0, 0.0)])
        car = Car((0.0, 0.0, 0.0), CarParams(steer_delay_s=delay))
        xs = np.arange(-1.0, 12.0, 0.05)
        drv = behavior_driver(np.c_[xs, np.zeros_like(xs)], False, v, 2.2, car)
        r = run(drv, world, car, guard, gate, lambda c: c.x > 9.0, t_max=40.0, low_visibility=lowvis)
        return r, drv.states, None
    raise ValueError(name)


def plan_driver(path_xy, closed, v, lane, car, car_repo=None):
    """PlanDriver with the team's Tracker / make_path / select, global path = path_xy (N, 2)."""
    import numpy as np
    from frenet_core import _build
    from planner_driver_core import PlanDriver, PlanDriverParams
    _, _, _, rd = team_code(car_repo)
    import pure_pursuit_driver as ppd                  # noqa: E402  (team, car repo)
    path = _build(path_xy[:, 0], path_xy[:, 1], np.full(len(path_xy), np.nan), closed)
    trk = ppd.Tracker(ppd.make_path(path_xy[:, 0], path_xy[:, 1], closed=closed), dict(speed_mps=v), wheelbase=0.26)
    rdp = rd.validate(dict(speed_mps=v))
    p = PlanDriverParams(speed_mps=v, v_avoid=min(v, 0.5), lane_half=lane / 2)
    pd = PlanDriver(path, p, trk, ppd.make_path, lambda scan, speed, d0: rd.select(scan, speed, d0, rdp))
    return PlanAdapter(pd, car)


def planner_lap(guard, gate, v, delay, lowvis=True, dropout=0.02, seed=0, lane=1.1, boxes=()):
    centre = rounded_rect()
    world = track_world(centre, lane=lane, dropout_rate=dropout, seed=seed, boxes=list(boxes))
    car = Car(start_pose(centre), CarParams(steer_delay_s=delay))
    prog = Progress(centre)
    drv = plan_driver(centre, True, v, lane, car)
    return run(drv, world, car, guard, gate, lambda c: prog.update(c.x, c.y) >= prog.L,
               t_max=prog.L / v + 30.0, low_visibility=lowvis), prog


def planner_popup(guard, gate, v, appear, lane, delay=0.15, lowvis=True, dropout=0.02, seed=0, box_x=6.0, box_y=0.0):
    import numpy as np
    world = corridor_world(length=box_x + 4.0, lane=lane, dropout_rate=dropout, seed=seed,
                           boxes=[Box(box_x, box_y, appear_m=appear)])
    car = Car((0.0, 0.0, 0.0), CarParams(steer_delay_s=delay))
    xs = np.arange(-1.0, box_x + 4.0, 0.05)
    drv = plan_driver(np.c_[xs, np.zeros_like(xs)], False, v, lane, car)
    return run(drv, world, car, guard, gate, lambda c: c.x - CarParams().body_rear > box_x + 0.3,
               t_max=(box_x + 2.0) / v + 20.0, low_visibility=lowvis)


def lap_run(Driver, guard, gate, mode, v, delay, lowvis=True, dropout=0.02, laps=1.0, seed=0, lane=1.1):
    centre = rounded_rect()
    world = track_world(centre, lane=lane, dropout_rate=dropout, seed=seed)
    car = Car(start_pose(centre), CarParams(steer_delay_s=delay))
    prog = Progress(centre)
    drv = Driver(dict(mode=mode, speed_mps=v))
    return run(drv, world, car, guard, gate, lambda c: prog.update(c.x, c.y) >= laps * prog.L,
               t_max=laps * prog.L / v + 30.0, low_visibility=lowvis), prog


def popup_run(Driver, guard, gate, mode, v, appear, lane, delay=0.15, lowvis=True, dropout=0.02, seed=0,
              box_x=6.0, box_y=0.0):
    world = corridor_world(length=box_x + 4.0, lane=lane, dropout_rate=dropout, seed=seed,
                           boxes=[Box(box_x, box_y, appear_m=appear)])
    car = Car((0.0, 0.0, 0.0), CarParams(steer_delay_s=delay))
    drv = Driver(dict(mode=mode, speed_mps=v))
    return run(drv, world, car, guard, gate, lambda c: c.x - CarParams().body_rear > box_x + 0.3,
               t_max=(box_x + 2.0) / v + 20.0, low_visibility=lowvis)


def fmt(r):
    return '%-11s t %6.1f  vmax %.2f  wall %.3f  box %s  reason %s%s' % (
        r.outcome, r.t, r.v_max, r.min_wall_m, '%.3f' % r.min_box_m if math.isfinite(r.min_box_m) else '  -  ',
        r.reason, '  +mux STOP' if r.mux_latched and r.outcome != 'GUARD_STOP' else '')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('what', choices=('laps', 'popup', 'planner', 'behavior'))
    ap.add_argument('--car-repo')
    ap.add_argument('--quick', action='store_true')
    ap.add_argument('--mode', choices=('wall', 'ftg', 'both'), default='both')
    ap.add_argument('--no-lowvis', action='store_true', help='mux auto_low_visibility_test off')
    a = ap.parse_args()
    Driver, guard, gate, rd = team_code(a.car_repo)
    print('team driver FTG_CORE_SOURCE:', getattr(rd, 'FTG_CORE_SOURCE', 'MISSING (not the ahmad/ftg-mode branch)'))
    lowvis = not a.no_lowvis
    modes = ('wall', 'ftg') if a.mode == 'both' else (a.mode,)
    t0 = time.time()
    if a.what == 'laps':
        speeds = (0.3, 0.7) if a.quick else (0.3, 0.5, 0.7, 1.0)
        delays = (0.15,) if a.quick else (0.15, 0.35)
        for mode in modes:
            for d in delays:
                for v in speeds:
                    r, prog = lap_run(Driver, guard, gate, mode, v, d, lowvis)
                    print('LAP  %-4s v %.1f delay %.2f  %s  at %.1f m of %.1f, xy (%.2f, %.2f)'
                          % (mode, v, d, fmt(r), prog.s, prog.L, r.pose[0], r.pose[1]), flush=True)
    elif a.what == 'behavior':
        names = ('lap', 'box_avoid') if a.quick else ('lap', 'pose_lost', 'box_wait', 'box_ftg', 'box_avoid')
        speeds = (0.5,) if a.quick else (0.3, 0.5, 0.7)
        for v in speeds:
            for n in names:
                r, states, prog = behavior_scenario(guard, gate, n, v=v, lowvis=lowvis)
                print('BEH %-9s v %.1f  %s  states %s' % (n, v, fmt(r), ' > '.join('%s@%.1f' % (s_, t_)
                                                                                  for t_, s_ in states)), flush=True)
    elif a.what == 'planner':
        speeds = (0.3, 0.7) if a.quick else (0.3, 0.5, 0.7)
        lap_speeds = speeds if a.quick else (0.3, 0.5, 0.7, 1.0)   # laps also at 1.0 (driven on the car, 9 Dec)
        delays = (0.15,) if a.quick else (0.15, 0.35)
        for d in delays:
            for v in lap_speeds:
                r, prog = planner_lap(guard, gate, v, d, lowvis)
                print('PLAN LAP v %.1f delay %.2f  %s  at %.1f m of %.1f' % (v, d, fmt(r), prog.s, prog.L), flush=True)
        appears = (0.8, 3.0) if a.quick else (0.6, 0.8, 1.0, 1.5, 2.0, 3.0, 4.0)   # planner shifts are >= 2 m long
        lanes = (1.1, 2.2) if a.quick else (1.1, 1.6, 2.2)
        for lane in lanes:
            for v in speeds:
                for ap_ in appears:
                    r = planner_popup(guard, gate, v, ap_, lane, lowvis=lowvis)
                    print('PLAN POP lane %.1f v %.1f appear %.1f  %s' % (lane, v, ap_, fmt(r)), flush=True)
    else:
        appears = (0.8, 1.5) if a.quick else (0.6, 0.8, 1.0, 1.5, 2.0)
        speeds = (0.5, 1.0) if a.quick else (0.3, 0.5, 0.7, 1.0)
        lanes = (1.6,) if a.quick else (1.1, 1.6, 2.2)
        for mode in modes:
            for lane in lanes:
                for v in speeds:
                    for ap_ in appears:
                        r = popup_run(Driver, guard, gate, mode, v, ap_, lane, lowvis=lowvis)
                        print('POP  %-4s lane %.1f v %.1f appear %.1f (stop needs %.2f)  %s'
                              % (mode, lane, v, ap_, stop_distance(v), fmt(r)), flush=True)
    print('done in %.0f s' % (time.time() - t0))


if __name__ == '__main__':
    main()
