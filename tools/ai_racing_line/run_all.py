#!/usr/bin/env python3
"""Run the GA racing line and the baselines for every scenario; write CSVs (team format), JSON summary and plots.

  python3 run_all.py [--map YAML] [--path CSV] [--out DIR] [--seeds 3] [--gens 800] [--quick]

Scenarios (limits of the car's Pure Pursuit speed rule; see README for where each number comes from):
  A_car_today   v_max 1.0, a_lat 1.5, accel 0.5, brake 1.0             (PP defaults, AUTO cap today)
  B_cap_1p5     v_max 1.5, a_lat 1.5, accel 0.5, brake 0.43 + 0.73 v    (mux ceiling, 5 A brake fit 6 Dec)
  C_3mps_lat1p5 v_max 3.0, a_lat 1.5, accel 1.5, brake 0.89 + 0.68 v    (15 A brake fit 6 Dec)
  D_3mps_lat3   same, a_lat 3.0
  E_3mps_lat5   same, a_lat 5.0
"""
import argparse
import json
import time
from multiprocessing import Pool
from pathlib import Path

import numpy as np

from ga import GAParams, classical, run_ga
from line import Limits, evaluate, geometry, speed_profile
from track import build_track, resample_closed

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
DEF_MAP = REPO / 'reference/real_car/maps_20261210/map_clean.yaml'
DEF_PATH = REPO / 'reference/real_car/maps_20261210/path_20261210.csv'

SCENARIOS = {
    'A_car_today': Limits(v_max=1.0, a_lat=1.5, a_accel=0.5, a_brake=1.0),
    'B_cap_1p5': Limits(v_max=1.5, a_lat=1.5, a_accel=0.5, a_brake=0.43, a_brake_slope=0.73),
    'C_3mps_lat1p5': Limits(v_max=3.0, a_lat=1.5, a_accel=1.5, a_brake=0.89, a_brake_slope=0.68),
    'D_3mps_lat3': Limits(v_max=3.0, a_lat=3.0, a_accel=1.5, a_brake=0.89, a_brake_slope=0.68),
    'E_3mps_lat5': Limits(v_max=3.0, a_lat=5.0, a_accel=1.5, a_brake=0.89, a_brake_slope=0.68),
}
M = 24          # GA control points (~1 m apart on this 23 m loop; tuned 12 Dec: 24 beat 30 / 40)

_T = None


def _init(map_yaml, path_csv):
    global _T
    _T = build_track(map_yaml, path_csv)


def _job(args):
    name, kind, seed, gens = args
    lim = SCENARIOS[name]
    t0 = time.time()
    hist = None
    if kind == 'ref':
        d = np.zeros(_T.n)
    elif kind in ('short', 'mincurv'):
        d = classical(_T, lim, kind, m=M)
    else:
        d, hist, _ = run_ga(_T, lim, GAParams(gens=gens, pop=100, seed=seed), m=M)
    e = evaluate(_T, d, lim)
    return dict(name=name, kind=kind, seed=seed, d=d, lap=e['lap'], feasible=e['feasible'],
                kappa_pct=e['kappa_pct'], length=float(e['seg'].sum()), v_max=float(e['v'].max()),
                v_mean=float(e['seg'].sum() / e['lap']), hist=hist, secs=time.time() - t0)


def wall_dist(gm, P, nrm, rmax=3.0, step=0.01):
    r = np.arange(step, rmax + step / 2, step)
    out = []
    for sgn in (1, -1):
        X = P[:, None, 0] + sgn * r[None, :] * nrm[:, None, 0]
        Y = P[:, None, 1] + sgn * r[None, :] * nrm[:, None, 1]
        hit = gm.clear(X.ravel(), Y.ravel()).reshape(X.shape) <= gm.res * 0.5
        first = np.where(hit.any(1), r[np.argmax(hit, 1)], rmax)
        out.append(first)
    return out[0], out[1]


def export(track, d, lim, out_csv):
    """Uniform 0.05 m team race-path CSV (x,y,yaw,s,curvature,wall_left_m,wall_right_m) + speed file
    (planned_speed_mps, global_path_node speed_file format). Lap time recomputed on the exported points, i.e. what
    the car's PP computes from this file's curvature column."""
    P = track.ref + d[:, None] * track.nrm
    U, L = resample_closed(P[:, 0], P[:, 1], 0.05)
    seg, kappa, yaw = geometry(U)
    v, lap = speed_profile(kappa, seg, lim)
    nrm = np.column_stack([-np.sin(yaw), np.cos(yaw)])
    wl, wr = wall_dist(track.gm, U, nrm)
    s = np.concatenate([[0], np.cumsum(seg[:-1])])
    with open(out_csv, 'w') as f:
        f.write('x,y,yaw,s,curvature,wall_left_m,wall_right_m\n')
        for row in zip(U[:, 0], U[:, 1], yaw, s, kappa, wl, wr):
            f.write('%.4f,%.4f,%.5f,%.4f,%.5f,%.3f,%.3f\n' % row)
    with open(str(out_csv).replace('.csv', '_speed.csv'), 'w') as f:
        f.write('index,s_m,x_m,y_m,curvature_1pm,planned_speed_mps\n')
        for i, row in enumerate(zip(s, U[:, 0], U[:, 1], kappa, v)):
            f.write('%d,%.4f,%.4f,%.4f,%.5f,%.3f\n' % ((i,) + row))
    clr = track.gm.clear(U[:, 0], U[:, 1])
    return dict(lap_export=round(lap, 3), clearance_min_m=round(float(clr.min()), 3), points=len(U),
                length_m=round(L, 3))


def plots(track, res, outdir):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    gm = track.gm
    h, w = gm.occ.shape
    ext = [gm.ox, gm.ox + w * gm.res, gm.oy, gm.oy + h * gm.res]
    names = list(SCENARIOS)
    labels = dict(ref='driven lap (10 Dec)', short='shortest path', mincurv='min curvature', ga='GA (best seed)')
    # 1. lines on the map, one panel per scenario, GA coloured by speed
    fig, axs = plt.subplots(len(names), 1, figsize=(11, 4.2 * len(names)))
    for ax, name in zip(axs, names):
        ax.imshow(gm.occ, cmap='Greys', extent=ext, origin='upper', alpha=0.8)
        lo = track.ref + track.lo[:, None] * track.nrm
        hi = track.ref + track.hi[:, None] * track.nrm
        ax.plot(*np.vstack([lo, lo[:1]]).T, color='0.75', lw=0.8)
        ax.plot(*np.vstack([hi, hi[:1]]).T, color='0.75', lw=0.8, label='allowed corridor')
        r = res[name]
        for kind, st in (('ref', dict(color='k', ls=':', lw=1.2)), ('mincurv', dict(color='tab:orange', lw=1.2))):
            P = track.ref + r[kind]['d'][:, None] * track.nrm
            ax.plot(*np.vstack([P, P[:1]]).T, label=f"{labels[kind]}: {r[kind]['lap']:.2f} s", **st)
        g = r['ga']
        e = evaluate(track, g['d'], SCENARIOS[name])
        sc = ax.scatter(e['P'][:, 0], e['P'][:, 1], c=e['v'], cmap='viridis', s=6,
                        label=f"GA: {g['lap']:.2f} s")
        fig.colorbar(sc, ax=ax, label='planned speed m/s', fraction=0.025)
        lim = SCENARIOS[name]
        ax.set_title(f'{name}: v_max {lim.v_max}, a_lat {lim.a_lat} m/s², accel {lim.a_accel}')
        ax.set_aspect('equal')
        ax.set_xlim(-5.0, 6.8)
        ax.set_ylim(-3.9, 0.9)
        ax.legend(loc='upper right', fontsize=8)
    fig.tight_layout()
    fig.savefig(outdir / 'lines_on_map.png', dpi=110)
    plt.close(fig)
    # 2. speed along the lap + convergence
    fig, axs = plt.subplots(len(names), 2, figsize=(13, 3.2 * len(names)))
    for (a1, a2), name in zip(axs, names):
        r = res[name]
        for kind, c in (('ref', 'k'), ('mincurv', 'tab:orange'), ('ga', 'tab:green')):
            e = evaluate(track, r[kind]['d'], SCENARIOS[name])
            s = np.concatenate([[0], np.cumsum(e['seg'][:-1])])
            a1.plot(s, e['v'], color=c, label=f"{labels[kind]} {r[kind]['lap']:.2f} s")
        a1.set_ylabel('speed m/s')
        a1.set_title(name)
        a1.legend(fontsize=8)
        for g in r['ga_all']:
            hh = g['hist']
            ok = hh[:, 1] < 999
            a2.plot(hh[ok, 0], hh[ok, 1], lw=1, label=f"seed {g['seed']}: {g['lap']:.2f} s")
        a2.axhline(r['mincurv']['lap'], color='tab:orange', ls='--', lw=1, label='min curvature')
        a2.set_ylabel('best lap time s')
        a2.set_xlabel('generation')
        a2.legend(fontsize=8)
    axs[-1, 0].set_xlabel('distance along the line m')
    fig.tight_layout()
    fig.savefig(outdir / 'speed_and_convergence.png', dpi=110)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', default=str(DEF_MAP))
    ap.add_argument('--path', default=str(DEF_PATH))
    ap.add_argument('--out', default=str(HERE / 'results'))
    ap.add_argument('--seeds', type=int, default=3)
    ap.add_argument('--gens', type=int, default=800)
    ap.add_argument('--quick', action='store_true', help='1 seed, 100 generations (smoke test)')
    a = ap.parse_args()
    if a.quick:
        a.seeds, a.gens = 1, 100
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    track = build_track(a.map, a.path)
    jobs = [(n, k, 0, 0) for n in SCENARIOS for k in ('ref', 'short', 'mincurv')]
    jobs += [(n, 'ga', s + 1, a.gens) for n in SCENARIOS for s in range(a.seeds)]
    t0 = time.time()
    with Pool(2, initializer=_init, initargs=(a.map, a.path)) as pool:
        rows = pool.map(_job, jobs, chunksize=1)
    res = {n: dict(ga_all=[]) for n in SCENARIOS}
    for r in rows:
        if r['kind'] == 'ga':
            res[r['name']]['ga_all'].append(r)
        else:
            res[r['name']][r['kind']] = r
    summary = dict(map=a.map, path=a.path, track_length_m=round(track.length, 3), corridor=dict(
        clear_m=track.clear_m, max_dev_m=track.max_dev, width_min=round(float((track.hi - track.lo).min()), 3),
        width_mean=round(float((track.hi - track.lo).mean()), 3), specks_removed=track.gm.specks),
        ga=dict(controls=M, pop=100, gens=a.gens, seeds=a.seeds), runtime_s=round(time.time() - t0, 1),
        scenarios={})
    for n, r in res.items():
        feas = [g for g in r['ga_all'] if g['feasible']]
        best = min(feas or r['ga_all'], key=lambda g: g['lap'])
        r['ga'] = best
        exp = export(track, best['d'], SCENARIOS[n], out / f'ga_line_{n}.csv')
        exp_mc = export(track, r['mincurv']['d'], SCENARIOS[n], out / f'mincurv_line_{n}.csv')
        laps = [g['lap'] for g in r['ga_all']]

        def row(x):
            return dict(lap_s=round(x['lap'], 3), feasible=x['feasible'], length_m=round(x['length'], 3),
                        v_mean=round(x['v_mean'], 3), v_peak=round(x['v_max'], 3),
                        steer_use_pct_of_85pct_lock=round(100 * x['kappa_pct'], 1))
        lim = SCENARIOS[n]
        summary['scenarios'][n] = dict(
            limits=lim.__dict__, ref=row(r['ref']), shortest=row(r['short']), mincurv=row(r['mincurv']),
            ga_best=row(best), ga_seeds_lap=[round(x, 3) for x in laps],
            ga_mean_lap=round(float(np.mean(laps)), 3), ga_secs=[round(g['secs']) for g in r['ga_all']],
            gain_vs_mincurv_pct=round(100 * (r['mincurv']['lap'] - best['lap']) / r['mincurv']['lap'], 2),
            export_ga=exp, export_mincurv=exp_mc)
    (out / 'summary.json').write_text(json.dumps(summary, indent=1))
    plots(track, res, out)
    print(json.dumps({n: dict(ref=s['ref']['lap_s'], ref_ok=s['ref']['feasible'], short=s['shortest']['lap_s'],
                              mincurv=s['mincurv']['lap_s'], ga=s['ga_best']['lap_s'], ga_seeds=s['ga_seeds_lap'],
                              gain_pct=s['gain_vs_mincurv_pct'], v_peak=s['ga_best']['v_peak'],
                              clr=s['export_ga']['clearance_min_m'], lap_exp=s['export_ga']['lap_export'])
                      for n, s in summary['scenarios'].items()}, indent=1))
    print('runtime', summary['runtime_s'], 's')


if __name__ == '__main__':
    main()
