#!/usr/bin/env python3
"""Offline closed-loop check of Follow-the-Gap on the team track (no ROS, no gym).

Kinematic bicycle (wheelbase 0.33 m), LiDAR 0.10 m ahead of the reference point,
30 Hz, ray-cast scans from sim_scan.py, crash = a wall point inside the car body
(-0.39..+0.19 m along, +-0.155 m across, laser frame). Starts at 4 points around
the centerline, facing along it. Result per start: LAP, CRASH, STALL (stopped > 2 s)
or TIMEOUT. A lap takes about 3-5 min of computer time per start.

Usage (after `uj`):
  python3 tools/behavior/ftg_offline_laps.py                       # FtgParams defaults
  python3 tools/behavior/ftg_offline_laps.py '{"max_steer": 0.10}'  # override params
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from ftg_core import FtgParams, ftg_step  # noqa: E402
from sim_scan import ANGLE_INC, ANGLE_MIN, MapRaycaster  # noqa: E402

M = str(HERE.parents[1] / 'maps') + '/'
rc = MapRaycaster(M + 'uj_technical_loop_v1.yaml')
cl = np.loadtxt(M + 'uj_technical_loop_v1_centerline.csv', delimiter=',', skiprows=1)[:, :2]
seg = np.hypot(*np.diff(np.vstack([cl, cl[:1]]), axis=0).T); S = np.concatenate([[0], np.cumsum(seg)])[:-1]; LAP = seg.sum()
ANG = ANGLE_MIN + ANGLE_INC * np.arange(1081)

def crashed(r):
    x, y = r * np.cos(ANG), r * np.sin(ANG)          # laser frame; body from -0.39 to +0.19 m, |y| < 0.155
    return bool(np.any(np.isfinite(r) & (x > -0.39) & (x < 0.19) & (np.abs(y) < 0.155)))

def run(p, i_start=0, secs=80, dt=1/30, L=0.33):
    x, y = cl[i_start]; nx = cl[(i_start + 1) % len(cl)]
    yaw = math.atan2(nx[1] - y, nx[0] - x)
    prog, last_i, stopped = 0.0, i_start, 0
    for k in range(int(secs / dt)):
        lx, ly = x + 0.1 * math.cos(yaw), y + 0.1 * math.sin(yaw)
        r = rc.scan(lx, ly, yaw, seed=k)
        if crashed(r):
            return dict(res='CRASH', t=k * dt, laps=prog / LAP)
        out = ftg_step(r, ANGLE_MIN, ANGLE_INC, p)
        v, d = out.speed, out.steer
        stopped = stopped + 1 if v == 0 else 0
        if stopped > 60:
            return dict(res='STALL', t=k * dt, laps=prog / LAP)
        x += v * math.cos(yaw) * dt; y += v * math.sin(yaw) * dt; yaw += v / L * math.tan(d) * dt
        i = int(np.argmin(np.hypot(cl[:, 0] - x, cl[:, 1] - y)))
        ds = (S[i] - S[last_i]) % LAP
        if ds > LAP / 2: ds -= LAP                       # went backwards
        prog += ds; last_i = i
        if prog >= LAP: return dict(res='LAP', t=k * dt, laps=prog / LAP)
    return dict(res='TIMEOUT', t=secs, laps=prog / LAP)

if __name__ == '__main__':
    kw = json.loads(sys.argv[1]) if len(sys.argv) > 1 else {}
    p = FtgParams(**kw)
    for i0 in (0, 175, 350, 525):
        r = run(p, i0)
        print(json.dumps(kw), 'start', i0, r['res'], 't', round(r['t'], 1), 'laps', round(r['laps'], 2), flush=True)
