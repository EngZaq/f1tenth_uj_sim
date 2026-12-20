#!/usr/bin/env python3
"""GA racing line vs the TUM minimum-curvature line, every scenario; CSVs (team format), summary, plots.

  python3 run_all.py [--map YAML] [--path CSV] [--out DIR] [--seeds 3] [--gens 600] [--quick]

v2 (12 Dec, after the first results):
- Baseline = TUM minimum curvature (tum_baseline.py, TUM's own trajectory_planning_helpers QP, re-linearised until
  converged). It does not depend on speed: one line, scored in every scenario.
- The GA works on the track RE-REFERENCED on the TUM line (same corridor rules, anchor = driven lap). On the raw
  driven lap the normals fan in at the tight corners (R ~ 0.8 m vs a 0.6 m corridor) and the v1 GA line had
  curvature ripple and failed the steering limit once re-sampled; on the TUM reference both are gone.
- Fitness = lap time + W_RIPPLE * integral (dkappa/ds)^2 ds (smoothness); steering limit tightened to K_MARGIN inside
  the GA so the exported line keeps its margin.
- Two GA variants: SEEDED (one individual = the TUM line; GA then only has to beat it) and RANDOM (no individual is
  the TUM line; the TUM line is only the coordinate frame).
- Every line (driven lap, TUM, GA) is judged by line.score_polyline on the re-sampled line: same yardstick.

Scenarios (limits of the car's Pure Pursuit speed rule; README says where each number comes from):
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

from ga import GAParams, run_ga
from line import Limits, geometry, score_polyline, speed_profile
from track import build_track, resample_closed, track_from_xy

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
    # max-speed line for the MPC in the Gym (14 Dec): Gym car wheelbase 0.33 m -> 85 % lock curvature 0.94 / 0.84
    'F_max_gym': Limits(v_max=7.0, a_lat=6.0, a_accel=5.0, a_brake=5.0, k_left=0.938, k_right=0.840),
    'G_max_gym8': Limits(v_max=8.0, a_lat=8.0, a_accel=6.0, a_brake=6.0, k_left=0.938, k_right=0.840),
    'H_max_gym10': Limits(v_max=9.0, a_lat=10.0, a_accel=8.0, a_brake=8.0, k_left=0.938, k_right=0.840),
    # 20 Dec: the real car on maps_20261220_odom (UJ car limits: 85 % lock, 15 A brake fits, a_lat 1.5 = PP default)
    'I_car_1p5': Limits(v_max=1.5, a_lat=1.5, a_accel=1.5, a_brake=0.89, a_brake_slope=0.68),
    'J_car_2': Limits(v_max=2.0, a_lat=1.5, a_accel=1.5, a_brake=0.89, a_brake_slope=0.68),
}
M = 24              # GA control points (~0.9 m apart)
W_RIPPLE = 0.05     # s per unit of integral (dkappa/ds)^2 ds (12 Dec: 0 / 0.01 / 0.05 tried; 0.05 smoothest, < 0.2 % lap)
K_MARGIN = 0.97     # GA uses 97 % of the (85 %) steering limit
KAPPA_TUM = 1.0653  # TUM takes one bound: the tighter (right) side

_T = None           # original track (driven lap)
_TT = None          # track re-referenced on the TUM line


def _init(map_yaml, path_csv, tum_xy, max_dev, controls):
    global _T, _TT, M
    M = controls
    _T = build_track(map_yaml, path_csv, max_dev=max_dev)
    _TT = track_from_xy(_T.gm, tum_xy[:, 0], tum_xy[:, 1], _T.ds, _T.clear_m, _T.max_dev, anchor=_T.ref)


def _job(args):
    name, variant, seed, gens = args
    lim = SCENARIOS[name]
    t0 = time.time()
    d, hist, _ = run_ga(_TT, lim, GAParams(gens=gens, pop=100, seed=seed, seed_with_ref=(variant == 'seeded')),
                        m=M, w_ripple=W_RIPPLE, k_margin=K_MARGIN)
    P = _TT.ref + d[:, None] * _TT.nrm
    s = score_polyline(_T, P, lim)
    return dict(name=name, variant=variant, seed=seed, P=P, hist=hist, secs=time.time() - t0,
                **{k: s[k] for k in ('lap', 'length', 'feasible', 'kappa_pct', 'clearance_min', 'dev_max',
                                     'ripple', 'v_mean', 'v_peak')})


def wall_dist(gm, P, nrm, rmax=3.0, step=0.01):
    r = np.arange(step, rmax + step / 2, step)
    out = []
    for sgn in (1, -1):
        X = P[:, None, 0] + sgn * r[None, :] * nrm[:, None, 0]
        Y = P[:, None, 1] + sgn * r[None, :] * nrm[:, None, 1]
        hit = gm.clear(X.ravel(), Y.ravel()).reshape(X.shape) <= gm.res * 0.5
        out.append(np.where(hit.any(1), r[np.argmax(hit, 1)], rmax))
    return out[0], out[1]


def export(track, P, lim, out_csv):
    """Uniform 0.05 m team race-path CSV (x,y,yaw,s,curvature,wall_left_m,wall_right_m) + speed file
    (planned_speed_mps, global_path_node speed_file format)."""
    U, L = resample_closed(P[:, 0], P[:, 1], 0.05)
    seg, kappa, yaw = geometry(U)
    v, lap = speed_profile(kappa, seg, lim)
    nrm = np.column_stack([-np.sin(yaw), np.cos(yaw)])
    wl, wr = wall_dist(track.gm, U, nrm)
    s = np.concatenate([[0], np.cumsum(seg[:-1])])
    with open(out_csv, 'w') as f:
        f.write('x,y,yaw,s,curvature,wall_left_m,wall_right_m\n')
        for row in zip(U[:, 0], U[:, 1], yaw, s, kappa, wl, wr):
            f.write('%.6f,%.6f,%.6f,%.5f,%.6f,%.3f,%.3f\n' % row)
    with open(str(out_csv).replace('.csv', '_speed.csv'), 'w') as f:
        f.write('index,s_m,x_m,y_m,curvature_1pm,planned_speed_mps\n')
        for i, row in enumerate(zip(s, U[:, 0], U[:, 1], kappa, v)):
            f.write('%d,%.4f,%.4f,%.4f,%.5f,%.3f\n' % ((i,) + row))
    return dict(lap_export=round(lap, 3), points=len(U), length_m=round(L, 3))


def _row(s):
    return dict(lap_s=round(s['lap'], 3), feasible=bool(s['feasible']), length_m=round(s['length'], 3),
                v_mean=round(s['v_mean'], 3), v_peak=round(s['v_peak'], 3),
                steer_use_pct_of_85pct_lock=round(100 * s['kappa_pct'], 1),
                clearance_min_m=round(s['clearance_min'], 3), dev_from_driven_max_m=round(s['dev_max'], 3),
                ripple=round(s['ripple'], 2))


def plots(track, tum_P, res, outdir):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    gm = track.gm
    h, w = gm.occ.shape
    ext = [gm.ox, gm.ox + w * gm.res, gm.oy, gm.oy + h * gm.res]
    names = list(SCENARIOS)
    fig, axs = plt.subplots(len(names), 1, figsize=(11, 4.2 * len(names)))
    lo = track.ref + track.lo[:, None] * track.nrm
    hi = track.ref + track.hi[:, None] * track.nrm
    for ax, name in zip(axs, names):
        r, lim = res[name], SCENARIOS[name]
        ax.imshow(gm.occ, cmap='Greys', extent=ext, origin='upper', alpha=0.8)
        ax.plot(*np.vstack([lo, lo[:1]]).T, color='0.75', lw=0.8)
        ax.plot(*np.vstack([hi, hi[:1]]).T, color='0.75', lw=0.8, label='allowed corridor')
        ax.plot(*np.vstack([track.ref, track.ref[:1]]).T, 'k:', lw=1.2,
                label=f"driven lap: {r['ref']['lap']:.2f} s{'' if r['ref']['feasible'] else ' (over steering limit)'}")
        ax.plot(*np.vstack([tum_P, tum_P[:1]]).T, color='tab:orange', lw=1.3, label=f"TUM min curvature: {r['tum']['lap']:.2f} s")
        g = r['ga']
        s = score_polyline(track, g['P'], lim)
        sc = ax.scatter(s['U'][:, 0], s['U'][:, 1], c=s['v'], cmap='viridis', s=6, label=f"GA: {g['lap']:.2f} s")
        fig.colorbar(sc, ax=ax, label='planned speed m/s', fraction=0.025)
        ax.set_title(f'{name}: v_max {lim.v_max}, a_lat {lim.a_lat} m/s², accel {lim.a_accel}')
        ax.set_aspect('equal')
        bb = np.vstack([lo, hi])
        ax.set_xlim(bb[:, 0].min() - 0.5, bb[:, 0].max() + 0.5)
        ax.set_ylim(bb[:, 1].min() - 0.5, bb[:, 1].max() + 0.5)
        ax.legend(loc='upper right', fontsize=8)
    fig.tight_layout()
    fig.savefig(outdir / 'lines_on_map.png', dpi=110)
    plt.close(fig)
    fig, axs = plt.subplots(len(names), 2, figsize=(13, 3.2 * len(names)))
    for (a1, a2), name in zip(axs, names):
        r, lim = res[name], SCENARIOS[name]
        for lab, P, c in (('driven lap', track.ref, 'k'), ('TUM min curvature', tum_P, 'tab:orange'),
                          ('GA', r['ga']['P'], 'tab:green')):
            s = score_polyline(track, P, lim)
            a1.plot(np.concatenate([[0], np.cumsum(s['seg'][:-1])]), s['v'], color=c, label=f"{lab} {s['lap']:.2f} s")
        a1.set_ylabel('speed m/s')
        a1.set_title(name)
        a1.legend(fontsize=8)
        for g in r['ga_all']:
            hh = g['hist']
            ok = hh[:, 1] < 999
            a2.plot(hh[ok, 0], hh[ok, 1], lw=1, ls='-' if g['variant'] == 'seeded' else '--',
                    label=f"{g['variant']} seed {g['seed']}: {g['lap']:.2f} s")
        a2.axhline(r['tum']['lap'], color='tab:orange', ls=':', lw=1.5, label='TUM min curvature')
        a2.set_ylabel('best fitness (s)')
        a2.set_xlabel('generation')
        a2.legend(fontsize=7)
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
    ap.add_argument('--gens', type=int, default=600)
    ap.add_argument('--quick', action='store_true', help='1 seed, 60 generations (smoke test)')
    ap.add_argument('--max-dev', type=float, default=0.6, help='max move from the reference lap (m); hall: 0.6 '
                    '(race_path rule, open map sides); a closed sim track: large, the walls bound the corridor')
    ap.add_argument('--controls', type=int, default=24, help='GA genes (~1 per metre of track)')
    ap.add_argument('--scenarios', default='', help='comma list (default all)')
    a = ap.parse_args()
    if a.quick:
        a.seeds, a.gens = 1, 60
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    global M
    M = a.controls
    if a.scenarios:
        for k in list(SCENARIOS):
            if k not in a.scenarios.split(','):
                del SCENARIOS[k]
    from tum_baseline import tum_min_curv      # needs trajectory_planning_helpers; imported here so other
    track = build_track(a.map, a.path, max_dev=a.max_dev)   # scripts can reuse this module without it
    kb = KAPPA_TUM
    try:
        tum_P, tum_hist = tum_min_curv(track, kb)
    except ValueError:
        # 20 Dec (car map 20261220_odom): its LEFT hairpin needs more than the right-side bound; TUM takes one bound
        kb = 1.1897
        print('TUM infeasible with kappa bound %.4f (the right side): retried with the left-side bound %.4f' %
              (KAPPA_TUM, kb))
        tum_P, tum_hist = tum_min_curv(track, kb)
    jobs = [(n, v, s + 1, a.gens) for n in SCENARIOS for v in ('seeded', 'random') for s in range(a.seeds)]
    with Pool(2, initializer=_init, initargs=(a.map, a.path, tum_P, a.max_dev, a.controls)) as pool:
        rows = pool.map(_job, jobs, chunksize=1)
    res = {n: dict(ga_all=[]) for n in SCENARIOS}
    for r in rows:
        res[r['name']]['ga_all'].append(r)
    summary = dict(map=a.map, path=a.path, track_length_m=round(track.length, 3), corridor=dict(
        clear_m=track.clear_m, max_dev_m=track.max_dev, specks_removed=track.gm.specks),
        tum=dict(qp_step_m=0.1, iterations=len(tum_hist), kappa_bound=kb),
        ga=dict(controls=M, pop=100, gens=a.gens, seeds=a.seeds, w_ripple=W_RIPPLE, k_margin=K_MARGIN),
        scenarios={})
    for n, lim in SCENARIOS.items():
        r = res[n]
        r['ref'] = score_polyline(track, track.ref, lim)
        r['tum'] = score_polyline(track, tum_P, lim)
        feas = [g for g in r['ga_all'] if g['feasible']]
        r['ga'] = min(feas or r['ga_all'], key=lambda g: g['lap'])
        by = {v: [g for g in r['ga_all'] if g['variant'] == v] for v in ('seeded', 'random')}
        exp = export(track, r['ga']['P'], lim, out / f'ga_line_{n}.csv')
        exp_t = export(track, tum_P, lim, out / f'tum_mincurv_line_{n}.csv')
        summary['scenarios'][n] = dict(
            limits=lim.__dict__, driven_lap=_row(r['ref']), tum_mincurv=_row(r['tum']), ga_best=_row(r['ga']),
            ga_best_variant=r['ga']['variant'],
            ga_seeded_laps=[round(g['lap'], 3) for g in by['seeded']],
            ga_random_laps=[round(g['lap'], 3) for g in by['random']],
            ga_all_feasible=all(g['feasible'] for g in r['ga_all']),
            gain_vs_tum_pct=round(100 * (r['tum']['lap'] - r['ga']['lap']) / r['tum']['lap'], 2),
            gain_random_best_vs_tum_pct=round(100 * (r['tum']['lap'] - min(g['lap'] for g in by['random']))
                                              / r['tum']['lap'], 2),
            export_ga=exp, export_tum=exp_t)
    summary['runtime_s'] = round(time.time() - t0, 1)
    (out / 'summary.json').write_text(json.dumps(summary, indent=1))
    np.savetxt(out / 'tum_mincurv_points.csv', tum_P, delimiter=',', header='x,y', comments='', fmt='%.4f')
    plots(track, tum_P, res, out)
    for n, s in summary['scenarios'].items():
        print(n, 'driven', s['driven_lap']['lap_s'], s['driven_lap']['feasible'], '| TUM', s['tum_mincurv']['lap_s'],
              '| GA', s['ga_best']['lap_s'], s['ga_best_variant'], 'seeded', s['ga_seeded_laps'], 'random',
              s['ga_random_laps'], '| gain', s['gain_vs_tum_pct'], '% (random', s['gain_random_best_vs_tum_pct'],
              '%) all feasible', s['ga_all_feasible'], 'ripple GA/TUM', s['ga_best']['ripple'],
              s['tum_mincurv']['ripple'], 'steer%', s['ga_best']['steer_use_pct_of_85pct_lock'])
    print('runtime', summary['runtime_s'], 's')


if __name__ == '__main__':
    main()
