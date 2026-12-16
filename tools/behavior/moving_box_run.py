#!/usr/bin/env python3
"""Moving boxes in the car-copy loop (task 2.3, 16 Dec): the behaviour driver with and without the moving layer.

World: the stadium (track_shapes B: 2 m straights, bends R 1.2 m, lane 1.2 m), the car on the racing line at 0.5
m/s, the team's guard + mux gate (car repo). A box moves with a scripted path:
  none        no box (the layer must change nothing)
  trail       a box on the line 2.5 m ahead, moving the same way at 0.25 m/s
  trail_stop  the same box stops after 6 s and stays
  crossing    a box crosses the lane at 0.3 m/s when the car is ~2 m before its path, then leaves the track
  oncoming    a box comes toward the car along the line at 0.2 m/s, then leaves the track
Pass (written before the run): no contact; box clearance >= 0.20 m; the lap is completed where the box leaves.
box_m '>0.9' = the box never came within 1.2 m of the car centre (the loop only measures nearer boxes).
  python3 tools/behavior/moving_box_run.py
"""
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from car_copy_core import Box, Car, CarParams, Progress, World, closed_segments, polyline_offset, run  # noqa: E402
from car_copy_run import BehaviorAdapter, plan_driver, team_code  # noqa: E402
from frenet_core import sd_to_xy  # noqa: E402
from hose_oval_takeover import FTG_BASE  # noqa: E402
from track_shapes import stadium  # noqa: E402


class MovingBox(Box):
    def __init__(self, fn, t_gone=None):
        x, y = fn(0.0)
        super().__init__(x, y, gone_after=t_gone)
        self.fn = fn


class MovingWorld(World):
    def update(self, pose, t=None):
        if t is not None:
            for i, b in enumerate(self.boxes):
                if isinstance(b, MovingBox) and not b.gone:
                    b.x, b.y = b.fn(t)
                    self._box_pts.pop(i, None)
        return super().update(pose, t)


def scenario(name, path):
    L = path.length
    on = lambda s, d: tuple(float(v) for v in sd_to_xy(path, s % L, d))  # noqa: E731
    if name == 'none':
        return []
    if name == 'trail':
        return [MovingBox(lambda t: on(2.5 + 0.25 * t, 0.0))]
    if name == 'trail_stop':
        return [MovingBox(lambda t: on(2.5 + 0.25 * min(t, 6.0), 0.0))]
    if name == 'crossing':       # right lane edge -> left edge at s = 4.5 m, starting when the car is ~2 m before it
        return [MovingBox(lambda t: on(4.5, -0.42 + 0.3 * max(0.0, t - 4.5)), t_gone=4.5 + 0.84 / 0.3)]
    if name == 'oncoming':
        return [MovingBox(lambda t: on(6.0 - 0.2 * t, 0.0), t_gone=12.0)]
    raise ValueError(name)


def case(name, moving, v=0.5, delay=0.15, laps=1.0):
    from behavior_driver_core import BehaviorDriver, BehaviorDriverParams
    from motion_core import MovingParams
    c = stadium()
    keep = np.r_[True, np.hypot(*np.diff(c, axis=0).T) > 1e-6]      # rounded_rect repeats corner joins
    c = c[keep]
    if np.hypot(*(c[-1] - c[0])) < 1e-6:
        c = c[:-1]
    lane = 1.2
    walls = np.vstack([closed_segments(polyline_offset(c, lane / 2)), closed_segments(polyline_offset(c, -lane / 2))])
    th = math.atan2(*(c[1] - c[0])[::-1])
    car = Car((float(c[0, 0]), float(c[0, 1]), th), CarParams(steer_delay_s=delay))
    Driver, guard, gate, _ = team_code()
    pa = plan_driver(c, True, v, lane, car)
    pa.pd.p.latch_blocked = False
    world = MovingWorld(walls, boxes=scenario(name, pa.pd.path), dropout_rate=0.02, seed=0)
    bd = BehaviorDriver(pa.pd, Driver(dict(mode='ftg', speed_mps=v, **FTG_BASE)),
                        BehaviorDriverParams(moving=MovingParams() if moving else None))
    drv = BehaviorAdapter(bd, car)
    acts = []
    orig = bd.step

    def step(*a, **k):
        o = orig(*a, **k)
        m = o.get('moving', 'off')
        if not acts or acts[-1][1] != m:
            acts.append((a[5], m))
        return o
    bd.step = step
    prog = Progress(c)
    goal = laps * prog.L
    r = run(drv, world, car, guard, gate, lambda cc: prog.update(cc.x, cc.y) >= goal, t_max=goal / v + 40.0,
            low_visibility=True)
    return r, drv.states, acts


def main():
    print('case        moving  outcome      t[s]  box_m   wall_m  moving layer        states')
    for name in ('none', 'trail', 'trail_stop', 'crossing', 'oncoming'):
        for moving in (False, True):
            r, st, acts = case(name, moving)
            box = '%.3f' % r.min_box_m if math.isfinite(r.min_box_m) else '>0.9 '
            a = ' > '.join('%s@%.1f' % (m, t) for t, m in acts[:6])
            s = ' > '.join('%s@%.1f' % (x, t) for t, x in st[:5])
            print('%-11s %-6s  %-11s %5.1f  %s  %.3f   %-19s %s%s' % (name, 'on' if moving else 'off', r.outcome, r.t,
                  box, r.min_wall_m, a if moving else '-', s, ('  (%s)' % r.reason) if r.outcome != 'DONE' else ''))


if __name__ == '__main__':
    main()
