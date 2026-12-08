#!/usr/bin/env python3
"""Offline closed loop of the local planner cycle (N3 logic without ROS).

Kinematic bicycle on the team route; each cycle does what local_planner_node.step()
does: (s, d) of the car -> plan() over the boxes -> pure_pursuit -> speed_command.
Boxes are placed like scripts/run_sim_boxes.zsh (s, d along the CENTERLINE, side 0.25 m)
and given to the planner as perfect detections (radius = half the side).
Contact = car centre closer than half-width + box half-diagonal to a box centre.

  python3 tools/behavior/lp_offline_run.py                    # sim limits
  python3 tools/behavior/lp_offline_run.py '{"max_steer": 0.315, "v_max": 0.3}'
  python3 tools/behavior/lp_offline_run.py '{"route_file": "reference/generated/sim_race_path.csv"}'   # team format (S5)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(HERE))
from follow_core import (EMPTY_MEMORY, confirm_obstacles, pure_pursuit, remember_obstacles,  # noqa: E402
                         speed_command, stitch_start)
from frenet_core import load_path, sd_to_xy, xy_to_sd  # noqa: E402
from local_planner_core import PlannerParams, frenet_slope, plan  # noqa: E402

ROUTE = REPO / "reference/generated/uj_technical_slam_01_registered.csv"
CENTER = REPO / "maps/uj_technical_loop_v1_centerline.csv"
BOXES = ((8.0, 0.35, 0.25), (17.0, -0.35, 0.25), (26.0, 0.30, 0.25))


def run(max_steer=0.4189, wheelbase=0.33, v_max=1.0, v_avoid=0.6, lookahead=0.8,
        laps=1.0, dt=0.05, boxes=BOXES, start_s=0.0, half_width=0.155,
        detector=False, drop=0.3, fov_deg=60.0, memory=2.0, seed=0, stitch=True, bias=0.0, route_file=None):
    route = load_path(Path(route_file).expanduser() if route_file else ROUTE)   # route_file: e.g. a race_path.py CSV (S5)
    center = load_path(CENTER)
    bx, by = sd_to_xy(center, np.array([b[0] for b in boxes]), np.array([b[1] for b in boxes]))
    side = np.array([b[2] for b in boxes])
    bs, bd = xy_to_sd(route, bx, by)
    pp = PlannerParams(max_steer=max_steer, wheelbase=wheelbase)
    x, y = sd_to_xy(route, start_s, 0.0)
    x, y = float(x), float(y)
    yaw = float(np.interp(start_s, route.s, route.h))
    last, dist, t = 0.0, 0.0, 0.0
    min_clear, max_steer_used, blocked, avoid_t = np.inf, 0.0, 0, 0.0
    max_abs_d = 0.0
    rng = np.random.default_rng(seed)
    mem, prev = EMPTY_MEMORY, (np.zeros(0), np.zeros(0))
    pplan = (np.zeros(0), np.zeros(0))
    while dist < laps * route.length and t < 600:
        s0, d0 = xy_to_sd(route, x, y)
        if detector:      # like the node: detector -> confirm (2 in a row) -> memory
            rel = np.arctan2(by - y, bx - x) - yaw
            rel = (rel + np.pi) % (2 * np.pi) - np.pi
            vis = (np.hypot(bx - x, by - y) <= 5.0) & (np.abs(rel) <= np.radians(fov_deg)) \
                & (rng.random(bx.size) > drop)
            ok = confirm_obstacles(*prev, bx[vis], by[vis], 0.3)
            prev = (bx[vis], by[vis])
            mem = remember_obstacles(mem, bx[vis][ok], by[vis][ok], side[vis][ok] / 2.0, t, memory, 0.3)
            if mem[0].size:
                ms, md = xy_to_sd(route, mem[0], mem[1])
                os_, od, orr = np.atleast_1d(ms), np.atleast_1d(md), mem[2]
            else:
                os_ = od = orr = np.zeros(0)
        else:
            os_, od, orr = bs, bd, side / 2.0
        m_car = frenet_slope(route, s0, yaw)
        d_st, m_st, used = stitch_start(*pplan, s0, d0, m_car, route.length, route.closed, 0.2) \
            if stitch else (d0, m_car, False)
        r = plan(route, s0, d_st, last, os_, od, orr, pp, slope0=m_st)
        if r.index < 0 and used:
            r = plan(route, s0, d0, last, os_, od, orr, pp, slope0=m_car)
        pplan = (r.s, r.d) if r.index >= 0 else (np.zeros(0), np.zeros(0))
        if r.index < 0:
            blocked += 1
            steer, v = 0.0, 0.0
            if blocked > 40:                       # 2 s blocked: give up, report
                break
        else:
            last = r.offset
            steer, _ = pure_pursuit(x, y, yaw, r.x, r.y, lookahead, wheelbase, max_steer)
            steer -= bias                      # actuator bias (car lags its path)
            avoiding = abs(r.offset) > 1e-6 or abs(d0) > 0.25
            v = speed_command(float("nan"), v_max, avoiding, v_avoid)
            avoid_t += dt if avoiding else 0.0
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw += v / wheelbase * math.tan(steer) * dt
        dist += v * dt
        t += dt
        clear = np.hypot(bx - x, by - y) - (half_width + side / 2 * math.sqrt(2))
        min_clear = min(min_clear, float(clear.min()))
        max_steer_used = max(max_steer_used, abs(steer))
        max_abs_d = max(max_abs_d, abs(d0))
    return dict(laps=round(dist / route.length, 2), time=round(t, 1), contacts=int(min_clear < 0),
                min_clearance=round(min_clear, 3), max_steer=round(max_steer_used, 3),
                max_abs_d=round(max_abs_d, 2), blocked_cycles=blocked, avoid_time=round(avoid_t, 1))


if __name__ == "__main__":
    kw = json.loads(sys.argv[1]) if len(sys.argv) > 1 else {}
    for s in (4.0, 13.0, 20.0, 30.0):
        print(kw, "start", s, run(start_s=s, **kw))
