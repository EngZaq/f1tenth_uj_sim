#!/usr/bin/env python3
"""Offline closed-loop check BEFORE the Gym: can the car's Pure Pursuit follow a line at speed?

Our own re-implementation (not the car's file) of the pure_pursuit_driver.py control law, with the car's defaults:
  Ld = clamp(0.3 + 0.5 v, 0.6, 1.6); steer = atan(2 L sin(alpha) / d), clamped left 0.349 / right 0.315 rad;
  speed target = the PP speed profile at the nearest point (v_max, a_lat, a_accel, a_brake: CONSTANT brake, as PP);
  optional steer_delay_s compensation (pose projected v * delay ahead on the last steering curvature, 11 Dec).
Plant: kinematic bicycle at the rear axle, wheelbase 0.26 m, steering = transport delay 0.26 s (10 Dec measure,
drive -> yaw on PP run 155250) + first-order lag 0.08 s; speed = first-order lag 0.3 s, limited by a_accel and by
the measured braking (15 A fit 0.89 + 0.68 v).
Checks (the car's stop rules + wall room): |XTE| <= 0.4 m, |heading error| <= 35 deg, wall clearance of the rear
axle and of the front bumper (0.305 m ahead) from the despeckled map.

  python3 closed_loop_check.py results/ga_line_C_3mps_lat1p5.csv --v-max 3.0 --a-lat 1.5 --a-accel 1.5 --a-brake 1.5
"""
import argparse
import json
import math

import numpy as np

from line import Limits, speed_profile
from track import load_map

L_WB = 0.26
STEER_L, STEER_R = 0.349, 0.315


def load_line(csv):
    a = np.genfromtxt(csv, delimiter=',', names=True)
    x, y, yaw, k = (np.asarray(a[c], float) for c in ('x', 'y', 'yaw', 'curvature'))
    seg = np.hypot(np.diff(np.append(x, x[0])), np.diff(np.append(y, y[0])))
    return dict(x=x, y=y, yaw=yaw, kappa=k, seg=seg, s=np.concatenate([[0], np.cumsum(seg[:-1])]), L=seg.sum())


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def run(line, gm, v_max, a_lat, a_accel, a_brake, laps=3, steer_delay=0.26, steer_tau=0.08, speed_tau=0.3,
        comp_delay=0.0, dt=0.005, dt_ctrl=0.05, brake_fit=(0.89, 0.68), speeds=None):
    """speeds (n,): planned speed per line point from a speed file (e.g. the friction-ellipse profile of
    formula_line.py) instead of PP's own rule. None = PP's rule (the car today)."""
    lim = Limits(v_max=v_max, a_lat=a_lat, a_accel=a_accel, a_brake=a_brake)
    prof, plan_lap = speed_profile(line['kappa'], line['seg'], lim)
    if speeds is not None:
        prof = np.minimum(np.asarray(speeds, float), v_max)
        vv = 0.5 * (prof + np.roll(prof, -1))
        plan_lap = float(np.sum(line['seg'] / np.maximum(vv, 1e-3)))
    n = len(line['x'])
    x, y, th = line['x'][0], line['y'][0], line['yaw'][0]
    v, delta, cmd_v, cmd_d = 0.0, 0.0, 0.0, 0.0
    q = [0.0] * int(round(steer_delay / dt_ctrl))
    idx, progress, t = 0, 0.0, 0.0
    lap_t, last_cross = [], 0.0
    xte_l, herr_l, clr_l, v_l, stops = [], [], [], [], []
    nsub = int(round(dt_ctrl / dt))
    T_max = laps * line['L'] / 0.3 + 10
    while len(lap_t) < laps and t < T_max:
        # --- controller (20 Hz) ---
        w = np.arange(idx, idx + 60) % n                       # forward search, as PP
        k = int(w[np.argmin((line['x'][w] - x) ** 2 + (line['y'][w] - y) ** 2)])
        if k < idx and idx - k > n / 2:
            progress += line['L']                              # wrapped: one lap done
            lap_t.append(t - last_cross)
            last_cross = t
        idx = k
        nx, ny = -math.sin(line['yaw'][k]), math.cos(line['yaw'][k])
        xte = (x - line['x'][k]) * nx + (y - line['y'][k]) * ny
        herr = wrap(th - line['yaw'][k])
        px, py, pth = x, y, th
        if comp_delay > 0 and v > 0:
            kap = math.tan(cmd_d) / L_WB
            ds = v * comp_delay
            if abs(kap) < 1e-6:
                px, py = x + ds * math.cos(th), y + ds * math.sin(th)
            else:
                pth = th + kap * ds
                px, py = x + (math.sin(pth) - math.sin(th)) / kap, y - (math.cos(pth) - math.cos(th)) / kap
            w2 = np.arange(k, k + 60) % n
            kk = int(w2[np.argmin((line['x'][w2] - px) ** 2 + (line['y'][w2] - py) ** 2)])
        else:
            kk = k
        Ld = min(1.6, max(0.6, 0.3 + 0.5 * v))
        j, acc = kk, 0.0
        while acc < Ld:
            acc += line['seg'][j]
            j = (j + 1) % n
        dx, dy = line['x'][j] - px, line['y'][j] - py
        c, s = math.cos(pth), math.sin(pth)
        lx, ly = c * dx + s * dy, -s * dx + c * dy
        cmd_d = max(-STEER_R, min(STEER_L, math.atan2(2 * L_WB * math.sin(math.atan2(ly, lx)), math.hypot(lx, ly))))
        cmd_v = float(prof[k])
        if abs(xte) > 0.4 or abs(math.degrees(herr)) > 35:
            stops.append(dict(t=round(t, 2), s=round(float(line['s'][k]), 2), xte=round(xte, 3),
                              herr_deg=round(math.degrees(herr), 1)))
        q.append(cmd_d)
        d_in = q.pop(0)
        # --- plant (5 ms) ---
        for _ in range(nsub):
            delta += (d_in - delta) * dt / steer_tau
            dv = (cmd_v - v) * dt / speed_tau
            dv = min(dv, a_accel * dt) if dv > 0 else max(dv, -(brake_fit[0] + brake_fit[1] * v) * dt)
            v = max(0.0, v + dv)
            x += v * math.cos(th) * dt
            y += v * math.sin(th) * dt
            th = wrap(th + v * math.tan(delta) / L_WB * dt)
            t += dt
        fx, fy = x + 0.305 * math.cos(th), y + 0.305 * math.sin(th)
        clr = float(min(gm.clear(np.array([x, fx]), np.array([y, fy]))))
        xte_l.append(xte)
        herr_l.append(herr)
        clr_l.append(clr)
        v_l.append(v)
    xte_a = np.abs(np.array(xte_l))
    steady = lap_t[1:] if len(lap_t) > 1 else lap_t                 # lap 1 includes the standing start
    return dict(planned_lap_s=round(plan_lap, 3), laps_done=len(lap_t), lap_times_s=[round(l, 2) for l in lap_t],
                flying_lap_s=round(float(np.mean(steady)), 3) if steady else None,
                xte_max_m=round(float(xte_a.max()), 3), xte_rms_m=round(float(np.sqrt(np.mean(xte_a ** 2))), 3),
                heading_err_max_deg=round(float(np.degrees(np.abs(herr_l).max())), 1),
                clearance_min_m=round(float(min(clr_l)), 3), v_max_reached=round(float(max(v_l)), 2),
                would_stop=len(stops) > 0, first_stops=stops[:3])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv')
    ap.add_argument('--map', default=None)
    ap.add_argument('--v-max', type=float, default=1.0)
    ap.add_argument('--a-lat', type=float, default=1.5)
    ap.add_argument('--a-accel', type=float, default=0.5)
    ap.add_argument('--a-brake', type=float, default=1.0)
    ap.add_argument('--comp-delay', type=float, default=0.0, help='PP steer_delay_s (0 = off, car default)')
    ap.add_argument('--laps', type=int, default=3)
    ap.add_argument('--speed-csv', default=None, help='planned_speed_mps per line point (the line\'s *_speed.csv)')
    a = ap.parse_args()
    from run_all import DEF_MAP
    gm = load_map(a.map or str(DEF_MAP))
    sp = None
    if a.speed_csv:
        sp = np.genfromtxt(a.speed_csv, delimiter=',', names=True)['planned_speed_mps']
    r = run(load_line(a.csv), gm, a.v_max, a.a_lat, a.a_accel, a.a_brake, laps=a.laps, comp_delay=a.comp_delay,
            speeds=sp)
    print(json.dumps(r, indent=1))


if __name__ == '__main__':
    main()
