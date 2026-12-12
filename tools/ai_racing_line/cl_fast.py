#!/usr/bin/env python3
"""ctypes wrapper of cl_sim.c: the closed-loop lap simulation (car's PP copy + delayed kinematic car) ~100x faster
than closed_loop_check.run, with the same equations. Compiled on first import (gcc -O3) next to this file.

  from cl_fast import run_fast
  r = run_fast(line, gm, v_max=3, a_lat=1.5, a_accel=1.5, a_brake=1.5, laps=3, comp_delay=0.0)

selftest(): run_fast == closed_loop_check.run on the exported lines (planned lap, laps, XTE, clearance, stop flag).
"""
import ctypes
import math
import subprocess
from pathlib import Path

import numpy as np

from line import Limits, speed_profile

HERE = Path(__file__).resolve().parent
SRC = HERE / 'cl_sim.c'
LIB = HERE / '_cl_sim.so'
_lib = None
D = ctypes.POINTER(ctypes.c_double)

WHEELBASE, STEER_L, STEER_R = 0.26, 0.349, 0.315
DELAY_S = 0.26          # measured: drive command -> yaw (10 Dec, PP run 155250)


def _load():
    global _lib
    if _lib is not None:
        return _lib
    if not LIB.exists() or LIB.stat().st_mtime < SRC.stat().st_mtime:
        subprocess.run(['gcc', '-O3', '-march=native', '-shared', '-fPIC', '-o', str(LIB), str(SRC), '-lm'],
                       check=True)
    lib = ctypes.CDLL(str(LIB))
    lib.cl_run.restype = None
    lib.cl_run.argtypes = ([ctypes.c_int] + [D] * 5 + [ctypes.c_double, D, ctypes.c_int, ctypes.c_int]
                           + [ctypes.c_double] * 3 + [ctypes.c_double] * 3 + [ctypes.c_int, ctypes.c_int]
                           + [ctypes.c_double] * 8 + [ctypes.c_double] * 2 + [ctypes.c_int, D])
    _lib = lib
    return lib


def _p(a):
    return np.ascontiguousarray(a, dtype=np.float64).ctypes.data_as(D)


class Grid:
    """Keeps the EDT array alive and contiguous for C."""

    def __init__(self, gm):
        self.edt = np.ascontiguousarray(gm.edt, dtype=np.float64)
        self.h, self.w = self.edt.shape
        self.res, self.ox, self.oy = gm.res, gm.ox, gm.oy


def line_arrays(P):
    """Closed polyline (uniform ~0.05 m) -> dict(x, y, yaw, kappa, seg, L) as closed_loop_check.load_line."""
    from line import geometry
    seg, kappa, yaw = geometry(P)
    return dict(x=np.ascontiguousarray(P[:, 0]), y=np.ascontiguousarray(P[:, 1]), yaw=yaw, kappa=kappa, seg=seg,
                L=float(seg.sum()))


def run_fast(line, grid, v_max, a_lat, a_accel, a_brake, laps=3, delay_s=DELAY_S, steer_tau=0.08, speed_tau=0.3,
             comp_delay=0.0, dt=0.005, dt_ctrl=0.05, brake_fit=(0.89, 0.68), xte_stop=0.4, herr_stop=35.0,
             stop_on_fail=False, prof=None):
    lib = _load()
    if not isinstance(grid, Grid):
        grid = Grid(grid)
    if prof is None:
        prof, plan = speed_profile(line['kappa'], line['seg'], Limits(v_max=v_max, a_lat=a_lat, a_accel=a_accel,
                                                                     a_brake=a_brake))
    else:
        plan = float('nan')
    out = np.zeros(10)
    keep = [np.ascontiguousarray(line[k], dtype=np.float64) for k in ('x', 'y', 'yaw', 'seg')]
    prof = np.ascontiguousarray(prof, dtype=np.float64)
    lib.cl_run(len(keep[0]), _p(keep[0]), _p(keep[1]), _p(keep[2]), _p(keep[3]), _p(prof), line['L'],
               _p(grid.edt), grid.h, grid.w, grid.res, grid.ox, grid.oy, WHEELBASE, STEER_L, STEER_R, laps,
               int(round(delay_s / dt_ctrl)), steer_tau, speed_tau, comp_delay, dt, dt_ctrl, a_accel, brake_fit[0],
               brake_fit[1], xte_stop, herr_stop, int(stop_on_fail), out.ctypes.data_as(D))
    return dict(planned_lap_s=round(plan, 3), flying_lap_s=None if math.isnan(out[0]) else float(out[0]),
                laps_done=int(out[1]), xte_max_m=float(out[2]), xte_rms_m=float(out[3]),
                heading_err_max_deg=float(out[4]), clearance_min_m=float(out[5]), v_max_reached=float(out[6]),
                would_stop=bool(out[7]), sim_time_s=float(out[8]))


def selftest():
    import time
    from closed_loop_check import load_line, run
    from track import load_map
    cases = [('results_gym_technical/ga_line_C_3mps_lat1p5.csv', '../../maps/uj_technical_loop_v1.yaml',
              (3.0, 1.5, 1.5, 1.5), 0.0),
             ('results_gym_technical/tum_mincurv_line_C_3mps_lat1p5.csv', '../../maps/uj_technical_loop_v1.yaml',
              (3.0, 1.5, 1.5, 1.5), 0.25),
             ('results/ga_line_B_cap_1p5.csv', '../../reference/real_car/maps_20261210/map_clean.yaml',
              (1.5, 1.5, 0.5, 1.0), 0.0)]
    for csv, mp, lim, comp in cases:
        gm = load_map(str(HERE / mp))
        ln = load_line(str(HERE / csv))
        t0 = time.time()
        a = run(ln, gm, *lim, laps=3, comp_delay=comp)
        t1 = time.time()
        b = run_fast(ln, Grid(gm), *lim, laps=3, comp_delay=comp)
        t2 = time.time()
        for k in ('laps_done', 'would_stop'):
            assert a[k] == b[k], (csv, k, a[k], b[k])
        for k, tol in (('flying_lap_s', 0.06), ('xte_max_m', 0.002), ('clearance_min_m', 0.002)):
            assert abs(a[k] - b[k]) <= tol, (csv, k, a[k], b[k])
        print(f'OK {csv}: python {a["flying_lap_s"]} s / C {b["flying_lap_s"]:.3f} s, xte {a["xte_max_m"]} / '
              f'{b["xte_max_m"]:.3f}, clr {a["clearance_min_m"]} / {b["clearance_min_m"]:.3f}, stop {b["would_stop"]}'
              f'  ({t1 - t0:.2f} s vs {1000 * (t2 - t1):.1f} ms)')
    print('cl_fast selftest OK')


if __name__ == '__main__':
    selftest()
