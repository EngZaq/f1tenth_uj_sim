#!/usr/bin/env python3
"""Car-copy runs (P12, S6): the team's real driver and mux guard in the car_copy_core loop.

Needs the car repo (F1TENTH_CAR_REPO, default ~/f1tenth_uj_car) on branch ahmad/ftg-mode (mode ftg).

  python3 tools/behavior/car_copy_run.py laps            # track: wall / ftg x 0.3-1.0 m/s x delay 0.15 / 0.35 s
  python3 tools/behavior/car_copy_run.py popup           # sudden box: appear distance x speed x lane, both modes
  python3 tools/behavior/car_copy_run.py laps --quick    # fewer rows (about a minute)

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
    """-> (Driver class, swept_path_guard, auto_path_gate) imported from the car repo."""
    repo = Path(car_repo or os.environ.get('F1TENTH_CAR_REPO', '~/f1tenth_uj_car')).expanduser()
    for sub in ('tools/real_car_tests', 'src/f1tenth_bringup/scripts'):
        sys.path.insert(0, str(repo / sub))
    import reactive_driver as rd                       # noqa: E402
    import physical_drive_mux as mux                   # noqa: E402
    return rd.Driver, rd.swept_path_guard, mux.auto_path_gate, rd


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
    return '%-11s t %6.1f  vmax %.2f  wall %.3f  box %s  reason %s' % (
        r.outcome, r.t, r.v_max, r.min_wall_m, '%.3f' % r.min_box_m if math.isfinite(r.min_box_m) else '  -  ',
        r.reason)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('what', choices=('laps', 'popup'))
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
