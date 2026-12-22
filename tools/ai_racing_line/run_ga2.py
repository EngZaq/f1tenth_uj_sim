#!/usr/bin/env python3
"""GA v2 on a car map (22 Dec): TUM seed line, GA2 per speed scenario, comparison table, car-format exports.

  python3 run_ga2.py --map <map_clean.yaml> --path <race path csv> --out <dir> [--gens 400] [--seeds 2]
                     [--controls 48] [--clear 0.45] [--max-dev 0.6] [--lat 1.5,2.0,2.5]

Scenarios: v_max 3.0, accel 1.5, brake 0.89 + 0.68 v (15 A fit), a_lat from --lat (the car's speed-profile rule,
pure_pursuit_driver.speed_profile; a_lat 1.5 = today's default). Every line (centre line, TUM, GA) is judged by
line.score_polyline on the re-sampled line (corridor clear_m / max_dev, 85 % steering lock).
Writes <out>/summary.json, <out>/ga2_line_lat<a>.csv (+ _speed.csv), <out>/tum_line.csv, <out>/lines.png.
"""
import argparse
import json
import time
from multiprocessing import Pool
from pathlib import Path

import numpy as np

from ga2 import GA2Params, run_ga2
from line import Limits, score_polyline
from run_all import _row, export
import track as trackmod
from track import build_track, track_from_xy

_T = _TT = None
_ARGS = None


def lim_for(lat):
    return Limits(v_max=3.0, a_lat=lat, a_accel=1.5, a_brake=0.89, a_brake_slope=0.68)


def _init(map_yaml, path_csv, clear, max_dev, tum_xy, controls, gens, pin=None, k_margin=0.99):
    global _T, _TT, _ARGS
    trackmod.PIN = pin
    _T = build_track(map_yaml, path_csv, clear_m=clear, max_dev=max_dev)
    _TT = track_from_xy(_T.gm, tum_xy[:, 0], tum_xy[:, 1], _T.ds, _T.clear_m, _T.max_dev, anchor=_T.ref)
    # 22 Dec: where the lane is narrower than 2 x clear (21 Dec map, --clear 0.50: 5 points, corridor width 0) the
    # TUM seed sits a few mm outside its own corridor and Deb's rule made every individual infeasible: the corridor
    # always contains the seed line (offset 0). The exported line is judged by score_polyline / line_check.py.
    _TT.lo = np.minimum(_TT.lo, 0.0)
    _TT.hi = np.maximum(_TT.hi, 0.0)
    _ARGS = (controls, gens, k_margin)


def _job(job):
    lat, seed = job
    controls, gens, k_margin = _ARGS
    lim = lim_for(lat)
    t0 = time.time()
    d, hist, dec, ph = run_ga2(_TT, lim, GA2Params(gens=gens, seed=seed), m=controls, k_margin=k_margin)
    P = _TT.ref + d[:, None] * _TT.nrm
    s = score_polyline(_T, P, lim)
    return dict(lat=lat, seed=seed, P=P, hist=hist, polish=ph, genes=dec.m, secs=round(time.time() - t0, 1),
                **{k: s[k] for k in ('lap', 'feasible', 'kappa_pct', 'clearance_min', 'dev_max', 'ripple', 'length')})


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--map', required=True)
    ap.add_argument('--path', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--gens', type=int, default=400)
    ap.add_argument('--seeds', type=int, default=2)
    ap.add_argument('--controls', type=int, default=48)
    ap.add_argument('--clear', type=float, default=0.45)
    ap.add_argument('--max-dev', type=float, default=0.6)
    ap.add_argument('--lat', default='1.5,2.0,2.5')
    ap.add_argument('--k-margin', type=float, default=0.99, help='share of the 85 %% steering limit the GA may use '
                    '(22 Dec map: the TUM seed uses 100.1 %% -> with 0.99 the seed is infeasible; 1.0 = the plain rule)')
    ap.add_argument('--pin-start', default='', help='"x,y,r,dev": within r m of (x, y) the line stays within dev m of '
                    'the reference lap (e.g. "0,0,1.2,0.05" = the start tape at the map origin)')
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    lats = [float(x) for x in a.lat.split(',')]
    pin = tuple(float(v) for v in a.pin_start.split(',')) if a.pin_start else None
    trackmod.PIN = pin
    from tum_baseline import tum_min_curv
    T = build_track(a.map, a.path, clear_m=a.clear, max_dev=a.max_dev)
    kb = 1.0653
    try:
        tum_P, _ = tum_min_curv(T, kb)
    except ValueError:
        kb = 1.1897
        tum_P, _ = tum_min_curv(T, kb)
    jobs = [(lat, s + 1) for lat in lats for s in range(a.seeds)]
    with Pool(2, initializer=_init, initargs=(a.map, a.path, a.clear, a.max_dev, tum_P, a.controls, a.gens, pin, a.k_margin)) as pool:
        rows = pool.map(_job, jobs, chunksize=1)
    summary = dict(map=a.map, path=a.path, track_length_m=round(T.length, 3),
                   corridor=dict(clear_m=a.clear, max_dev_m=a.max_dev, pin_start=pin), tum_kappa_bound=kb,
                   ga2=dict(controls=a.controls, pop=GA2Params().pop, gens=a.gens, seeds=a.seeds, k_margin=a.k_margin), scenarios={})
    export(T, tum_P, lim_for(2.0), out / 'tum_line.csv')
    best_by = {}
    for lat in lats:
        lim = lim_for(lat)
        rs = [r for r in rows if r['lat'] == lat]
        feas = [r for r in rs if r['feasible']]
        b = min(feas or rs, key=lambda r: r['lap'])
        best_by[lat] = b
        ref, tum = score_polyline(T, T.ref, lim), score_polyline(T, tum_P, lim)
        exp = export(T, b['P'], lim, out / ('ga2_line_lat%.1f.csv' % lat))
        summary['scenarios']['lat%.1f' % lat] = dict(
            limits=lim.__dict__, centerline=_row(ref), tum=_row(tum),
            ga2=dict(lap_s=round(b['lap'], 3), feasible=bool(b['feasible']), steer_pct_of_85pct_lock=round(100 * b['kappa_pct'], 1),
                     clearance_min_m=round(b['clearance_min'], 3), dev_max_m=round(b['dev_max'], 3),
                     length_m=round(b['length'], 3), ripple=round(b['ripple'], 2), genes=b['genes'], seed=b['seed']),
            ga2_laps_all=[(r['seed'], round(r['lap'], 3), bool(r['feasible'])) for r in rs],
            gain_ga2_vs_centerline_pct=round(100 * (ref['lap'] - b['lap']) / ref['lap'], 1),
            gain_ga2_vs_tum_pct=round(100 * (tum['lap'] - b['lap']) / tum['lap'], 2),
            export=exp)
        s = summary['scenarios']['lat%.1f' % lat]
        print('a_lat %.1f: centre line %.2f s (feasible %s) | TUM %.2f s | GA2 %.2f s (feasible %s, steer %.0f %%, clr %.3f m)'
              ' | GA2 vs centre line -%.1f %%, vs TUM -%.2f %% | all GA runs %s' % (
                  lat, ref['lap'], ref['feasible'], tum['lap'], b['lap'], b['feasible'], 100 * b['kappa_pct'],
                  b['clearance_min'], s['gain_ga2_vs_centerline_pct'], s['gain_ga2_vs_tum_pct'], s['ga2_laps_all']),
              flush=True)
    summary['runtime_s'] = round(time.time() - t0, 1)
    (out / 'summary.json').write_text(json.dumps(summary, indent=1))
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        gm = T.gm
        h, w = gm.occ.shape
        ext = [gm.ox, gm.ox + w * gm.res, gm.oy, gm.oy + h * gm.res]
        fig, axs = plt.subplots(len(lats), 1, figsize=(12, 4.6 * len(lats)))
        for ax, lat in zip(np.atleast_1d(axs), lats):
            lim = lim_for(lat)
            ax.imshow(gm.occ, cmap='Greys', extent=ext, origin='upper', alpha=0.8)
            ax.plot(*np.vstack([T.ref, T.ref[:1]]).T, 'k:', lw=1.2, label='centre line (today) %.2f s' % score_polyline(T, T.ref, lim)['lap'])
            ax.plot(*np.vstack([tum_P, tum_P[:1]]).T, color='tab:orange', lw=1.3, label='TUM min curvature %.2f s' % score_polyline(T, tum_P, lim)['lap'])
            s = score_polyline(T, best_by[lat]['P'], lim)
            sc = ax.scatter(s['U'][:, 0], s['U'][:, 1], c=s['v'], cmap='viridis', s=6, label='GA v2 %.2f s' % s['lap'])
            fig.colorbar(sc, ax=ax, label='planned speed m/s', fraction=0.025)
            ax.set_title('a_lat %.1f m/s², v_max 3.0, accel 1.5' % lat)
            ax.set_aspect('equal')
            ax.legend(loc='upper right', fontsize=8)
            bb = T.ref
            ax.set_xlim(bb[:, 0].min() - 1, bb[:, 0].max() + 1)
            ax.set_ylim(bb[:, 1].min() - 1, bb[:, 1].max() + 1)
        fig.tight_layout()
        fig.savefig(out / 'lines.png', dpi=110)
    except Exception as e:  # plotting is optional
        print('plot skipped:', e)
    print('runtime %.0f s' % summary['runtime_s'])


if __name__ == '__main__':
    main()
