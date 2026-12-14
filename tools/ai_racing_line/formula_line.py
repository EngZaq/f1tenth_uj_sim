#!/usr/bin/env python3
"""Race-car ("Formula") cornering for the GA racing line: friction-ellipse speed model + corner analysis.

Why: with the car's PP speed rule (lateral and longitudinal limits independent) the car can brake hard and corner
at the limit at the same time, so the cheapest line is close to the shortest one and the GA has no reason to take
a race car's out-in-out, late-apex line. A real race car shares one grip budget between cornering and braking /
accelerating (friction ellipse, "g-g diagram"; Heilmeier et al. 2019, Kapania et al. 2016, Christ et al. 2021).
This script runs the same GA (ga.py, unchanged) with line.speed_profile_gg as its lap-time model and measures, per
corner, whether the line behaves like a race car:
  entry  where the line is in the corridor 1 m before the corner   (1 = outside edge, 0 = inside edge)
  apex   where it is at the corner                                  (race car: near 0)
  exit   where it is 1 m after the corner                          (race car: back near 1)
  apex_shift_m   where the line's slowest point is, relative to the corner's tightest point (+ = later = late apex)
  phases         share of the lap braking / accelerating / at the cornering limit / at v_max

  python3 formula_line.py [--gens 300] [--pop 80] [--seeds 2] [--scenarios C,D,E] [--out results_formula]

Offline, NumPy / SciPy only (TUM line read from results/tum_mincurv_points.csv, no TUM library needed).
"""
import argparse
import json
import time
from dataclasses import replace
from multiprocessing import Pool
from pathlib import Path

import numpy as np

from ga import GAParams, run_ga
from line import Limits, geometry, grip_use, score_polyline
from run_all import DEF_MAP, DEF_PATH, HERE, K_MARGIN, SCENARIOS, W_RIPPLE, export
from track import build_track, dev_from, track_from_xy

LOOK_M = 1.0          # entry / exit are read this far before / after the corner
CORNER_KAPPA = 0.35   # a corner: smoothed driven-lap curvature above this (R < ~2.9 m)
_T = _TT = None


def _init(map_yaml, path_csv, tum_xy, controls, max_dev, clear_m=0.45):
    global _T, _TT
    _T = build_track(map_yaml, path_csv, max_dev=max_dev, clear_m=clear_m)
    _TT = track_from_xy(_T.gm, tum_xy[:, 0], tum_xy[:, 1], _T.ds, _T.clear_m, _T.max_dev, anchor=_T.ref)
    _T.controls = controls


def _job(a):
    name, gg, variant, seed, gens, pop = a
    lim = replace(SCENARIOS[name], gg=gg)
    t0 = time.time()
    d, hist, _ = run_ga(_TT, lim, GAParams(gens=gens, pop=pop, seed=seed, seed_with_ref=(variant == 'seeded')),
                        m=_T.controls, w_ripple=W_RIPPLE, k_margin=K_MARGIN)
    P = _TT.ref + d[:, None] * _TT.nrm
    s = score_polyline(_T, P, lim)
    return dict(name=name, gg=gg, variant=variant, seed=seed, P=P, hist=hist, lap=s['lap'],
                feasible=s['feasible'], secs=time.time() - t0)


def corners(track):
    """Corners of the driven lap: stretches where its curvature (smoothed over ~0.5 m) stays above CORNER_KAPPA.
    Returns [(start, end, middle, sign)] as driven-lap indices (end may be past n: it wraps); sign + = left turn."""
    _, k, _ = geometry(track.ref)
    n, w = len(k), max(1, int(0.25 / track.ds))
    ks = np.convolve(np.concatenate([k[-w:], k, k[:w]]), np.ones(2 * w + 1) / (2 * w + 1), 'valid')
    on = np.abs(ks) > CORNER_KAPPA
    if on.all() or not on.any():
        return []
    r = int(np.argmin(on))                      # start the scan on a straight so no corner is cut in two
    out, i = [], 0
    while i < n:
        j = (r + i) % n
        if on[j]:
            a = i
            while i < n and on[(r + i) % n]:
                i += 1
            st, en = r + a, r + i - 1
            if (en - st) * track.ds >= 0.5:      # ignore wiggles shorter than 0.5 m
                out.append((st % n, st % n + (en - st), (st + en) // 2 % n, float(np.sign(ks[(st + en) // 2 % n]))))
        i += 1
    return sorted(out)


def lateral(track, P):
    """Signed offset (+ = left) of line P from the driven lap at every driven-lap point, and the index on P."""
    from scipy.spatial import cKDTree
    j = cKDTree(P).query(track.ref)[1]
    return np.einsum('ij,ij->i', P[j] - track.ref, track.nrm), j


def analyse(track, P, lim):
    """Race-car checks of line P under limits lim (see module doc)."""
    s = score_polyline(track, P, lim)
    U, v, k, seg = s['U'], s['v'], s['kappa'], s['seg']
    n = len(v)
    dv2 = (np.roll(v, -1) ** 2 - v ** 2) / (2 * np.maximum(seg, 1e-6))      # longitudinal accel along the line
    ay = v ** 2 * np.abs(k)
    t = seg / np.maximum(0.5 * (v + np.roll(v, -1)), 1e-3)
    brake = dv2 < -0.05
    accel = dv2 > 0.05
    limit = (ay > 0.97 * lim.a_lat) & ~brake & ~accel
    vmax = (v > 0.99 * lim.v_max) & ~brake & ~accel
    T = t.sum()
    phases = {kk: round(100 * float(t[m].sum() / T), 1) for kk, m in
              (('braking_pct', brake), ('accelerating_pct', accel), ('cornering_at_limit_pct', limit),
               ('flat_out_at_v_max_pct', vmax))}
    off, jj = lateral(track, U)
    n_t = track.n
    look = int(LOOK_M / track.ds)

    def outside(i, sgn):
        i %= n_t
        w = max(track.hi[i] - track.lo[i], 1e-6)          # left turn: inside = left = hi side
        return float(np.clip((track.hi[i] - off[i]) / w if sgn > 0 else (off[i] - track.lo[i]) / w, 0, 1))

    out = []
    for st, en, mid, sgn in corners(track):
        span = np.arange(st, en + 1) % n_t
        side = np.array([outside(i, sgn) for i in span])
        apex = int(span[int(np.argmin(side))])                         # where the line is most inside
        slow = int(span[int(np.argmin(v[jj[span]]))])                  # slowest point of the line in the corner
        sh = lambda i: (((i - mid + n_t // 2) % n_t) - n_t // 2) * track.ds
        out.append(dict(from_m=round(st * track.ds, 1), to_m=round((en % n_t) * track.ds, 1),
                        turn='left' if sgn > 0 else 'right',
                        entry=round(outside(st - look, sgn), 2), apex=round(float(side.min()), 2),
                        exit=round(outside(en + look, sgn), 2), apex_after_middle_m=round(sh(apex), 2),
                        slowest_after_middle_m=round(sh(slow), 2), min_speed=round(float(v[jj[span]].min()), 2),
                        exit_speed=round(float(v[jj[(en + look) % n_t]]), 2)))
    oio = [c for c in out if c['entry'] >= 0.6 and c['apex'] <= 0.4 and c['exit'] >= 0.6]
    phases['peak_combined_grip'] = round(float(grip_use(v, k, seg, lim).max()), 2)
    return dict(lap_s=round(s['lap'], 3), feasible=bool(s['feasible']), length_m=round(s['length'], 3),
                steer_use_pct=round(100 * s['kappa_pct'], 1), phases=phases, corners=out,
                out_in_out_corners=f'{len(oio)} of {len(out)}',
                mean_apex_after_middle_m=round(float(np.mean([c['apex_after_middle_m'] for c in out])), 2) if out else None)


def load_line(csv):
    a = np.genfromtxt(csv, delimiter=',', names=True)
    return np.column_stack([a['x'], a['y']])


def plot(track, lines, lim, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    gm = track.gm
    h, w = gm.occ.shape
    ext = [gm.ox, gm.ox + w * gm.res, gm.oy, gm.oy + h * gm.res]
    lo = track.ref + track.lo[:, None] * track.nrm
    hi = track.ref + track.hi[:, None] * track.nrm
    fig, axs = plt.subplots(len(lines), 1, figsize=(11, 4.2 * len(lines)))
    for ax, (lab, P) in zip(np.atleast_1d(axs), lines.items()):
        s = score_polyline(track, P, lim)
        U, v, seg = s['U'], s['v'], s['seg']
        dv2 = (np.roll(v, -1) ** 2 - v ** 2) / (2 * np.maximum(seg, 1e-6))
        col = np.where(dv2 < -0.05, 'tab:red', np.where(dv2 > 0.05, 'tab:green', 'tab:blue'))
        ax.imshow(gm.occ, cmap='Greys', extent=ext, origin='upper', alpha=0.8)
        for B in (lo, hi):
            ax.plot(*np.vstack([B, B[:1]]).T, color='0.7', lw=0.8)
        ax.scatter(U[:, 0], U[:, 1], c=col, s=5)
        for st, en, mid, _ in corners(track):
            ax.plot(*track.ref[mid], 'k+', ms=10)
            for e in (st, en % track.n):
                ax.plot(*track.ref[e], 'k|', ms=7)
        ax.set_title(f'{lab}: {s["lap"]:.2f} s   red = braking, green = accelerating, blue = steady '
                     f'(+ = corner middle, | = corner start/end)', fontsize=9)
        bb = np.vstack([lo, hi])
        ax.set_xlim(bb[:, 0].min() - 0.4, bb[:, 0].max() + 0.4)
        ax.set_ylim(bb[:, 1].min() - 0.4, bb[:, 1].max() + 0.4)
        ax.set_aspect('equal')
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', default=str(DEF_MAP))
    ap.add_argument('--path', default=str(DEF_PATH))
    ap.add_argument('--tum', default=str(HERE / 'results/tum_mincurv_points.csv'))
    ap.add_argument('--old', default=str(HERE / 'results'), help='folder with the v2 GA lines (ga_line_<name>.csv)')
    ap.add_argument('--out', default=str(HERE / 'results_formula'))
    ap.add_argument('--scenarios', default='C_3mps_lat1p5,D_3mps_lat3,E_3mps_lat5')
    ap.add_argument('--seeds', type=int, default=2)
    ap.add_argument('--gens', type=int, default=300)
    ap.add_argument('--pop', type=int, default=80)
    ap.add_argument('--controls', type=int, default=24)
    ap.add_argument('--workers', type=int, default=4)
    ap.add_argument('--max-dev', type=float, default=0.6, help='hall 0.6 (team rule); closed sim track: 1.0')
    ap.add_argument('--clear', type=float, default=0.45, help='min line-to-wall distance [m] (car half-width 0.155)')
    ap.add_argument('--no-baseline', action='store_true', help='skip the GA runs with the PP speed rule')
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    names = a.scenarios.split(',')
    tum = np.genfromtxt(a.tum, delimiter=',', names=True)
    tum_P = np.column_stack([tum['x'], tum['y']])
    t0 = time.time()
    models = (True,) if a.no_baseline else (False, True)       # PP speed rule (v2 GA, same budget) and race-car
    jobs = [(n, gg, v, s + 1, a.gens, a.pop) for n in names for gg in models for v in ('seeded', 'random')
            for s in range(a.seeds)]
    with Pool(a.workers, initializer=_init, initargs=(a.map, a.path, tum_P, a.controls, a.max_dev, a.clear)) as pool:
        rows = pool.map(_job, jobs, chunksize=1)
    track = build_track(a.map, a.path, max_dev=a.max_dev, clear_m=a.clear)
    summary = dict(model='friction ellipse (line.speed_profile_gg)', gens=a.gens, pop=a.pop, seeds=a.seeds,
                   runtime_s=None, scenarios={})
    for n in names:
        lim_pp, lim_gg = SCENARIOS[n], replace(SCENARIOS[n], gg=True)
        def best_of(gg):
            runs = [r for r in rows if r['name'] == n and r['gg'] == gg]
            return (min([r for r in runs if r['feasible']] or runs, key=lambda r: r['lap']) if runs else None), runs
        best, runs = best_of(True)
        base, base_runs = best_of(False)
        lines = {'TUM min curvature': tum_P}
        if base is not None:
            lines['GA, car PP speed rule'] = base['P']
        else:
            old_csv = Path(a.old) / f'ga_line_{n}.csv'
            if old_csv.exists():
                lines['GA v2 CSV (PP speed rule)'] = load_line(old_csv)
        lines['GA race-car (friction ellipse)'] = best['P']
        sc = {}
        for lab, P in lines.items():
            sc[lab] = dict(race_car_model=analyse(track, P, lim_gg),
                           pp_rule_lap_s=round(score_polyline(track, P, lim_pp)['lap'], 3))
        summary['scenarios'][n] = dict(
            limits=lim_gg.__dict__, lines=sc,
            ga_runs=[dict(model='ellipse' if r['gg'] else 'pp_rule', variant=r['variant'], seed=r['seed'],
                          lap_s=round(r['lap'], 3), feasible=r['feasible'], secs=round(r['secs']))
                     for r in runs + base_runs])
        np.save(out / f'ga_formula_{n}_points.npy', best['P'])
        export(track, best['P'], lim_gg, out / f'ga_formula_line_{n}.csv')       # race-car speeds in _speed.csv
        export(track, tum_P, lim_pp, out / f'tum_line_{n}.csv')                  # baselines, PP-rule speeds
        if base is not None:
            export(track, base['P'], lim_pp, out / f'ga_pprule_line_{n}.csv')
            np.save(out / f'ga_pprule_{n}_points.npy', base['P'])
        plot(track, lines, lim_gg, out / f'formula_{n}.png')
        print(f'\n== {n}  (race-car model lap / PP-rule lap / out-in-out corners / mean apex shift / phases)')
        for lab, r in sc.items():
            m = r['race_car_model']
            print(f'  {lab:32s} {m["lap_s"]:7.3f} s  {r["pp_rule_lap_s"]:7.3f} s  feasible {m["feasible"]}  '
                  f'OIO {m["out_in_out_corners"]}  apex after middle {m["mean_apex_after_middle_m"]} m  {m["phases"]}')
            for c in m['corners']:
                print('      ', c)
        print('  GA runs:', [('ellipse' if r['gg'] else 'pp', r['variant'], r['seed'], round(r['lap'], 3), r['feasible'])
                             for r in runs + base_runs])
    summary['runtime_s'] = round(time.time() - t0, 1)
    (out / 'summary.json').write_text(json.dumps(summary, indent=1))
    print('runtime', summary['runtime_s'], 's')


if __name__ == '__main__':
    main()
