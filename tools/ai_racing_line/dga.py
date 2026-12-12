#!/usr/bin/env python3
"""Delay-aware GA (research plan E3 / RQ3): the racing line is scored by how fast the car's Pure Pursuit, with the
measured 0.26 s actuation delay, actually drives it - not by its planned lap.

Fitness of a line (minimised):
  closed-loop flying lap (cl_fast: our PP copy + delayed kinematic car, lap 2 of 2) + 0.05 * ripple
Constraints (Deb's rule: any violation ranks below every feasible line):
  open loop: corridor (>= 0.45 m from walls, <= max_dev from the reference lap) and <= 97 % of the 85 % steering lock;
  closed loop: max |XTE| <= 0.30 m (the car stops at 0.40), min clearance (rear axle and front bumper) >= 0.25 m,
  2 laps completed.
Same GA as ga.py (tournament, SBX, point + bump mutation, elitism) on the TUM-referenced corridor. Seeded variant:
the open-loop GA line and the TUM line are in the first population; random variant: neither.

  python3 dga.py --track technical --scenario C --comp 0.0      (writes results_dga/)
"""
import argparse
import json
import time
from multiprocessing import Pool
from pathlib import Path

import numpy as np

from cl_fast import Grid, run_fast
from ga import Decoder, GAParams, _smooth_random
from line import Limits, evaluate, geometry, ripple, score_polyline, speed_profile
from track import build_track, resample_closed, track_from_xy
from tum_baseline import tum_min_curv

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
TRACKS = {
    'hall': dict(map=REPO / 'reference/real_car/maps_20261210/map_clean.yaml',
                 path=REPO / 'reference/real_car/maps_20261210/path_20261210.csv', max_dev=0.6, m=24,
                 res=HERE / 'results'),
    'technical': dict(map=REPO / 'maps/uj_technical_loop_v1.yaml',
                      path=REPO / 'maps/uj_technical_loop_v1_centerline.csv', max_dev=1.0, m=36,
                      res=HERE / 'results_gym_technical'),
}
# Limits of the line (open loop) and the PP parameters the car runs with (constant brake, as PP)
SCEN = {
    'B': dict(lim=Limits(v_max=1.5, a_lat=1.5, a_accel=0.5, a_brake=0.43, a_brake_slope=0.73),
              pp=dict(v_max=1.5, a_lat=1.5, a_accel=0.5, a_brake=1.0), name='B_cap_1p5'),
    'C': dict(lim=Limits(v_max=3.0, a_lat=1.5, a_accel=1.5, a_brake=0.89, a_brake_slope=0.68),
              pp=dict(v_max=3.0, a_lat=1.5, a_accel=1.5, a_brake=1.5), name='C_3mps_lat1p5'),
}
XTE_MAX, CLR_MIN = 0.30, 0.25
W_RIPPLE, K_MARGIN = 0.05, 0.97

_S = {}


def closed_loop(track, P, pp, comp, delay, laps=2):
    seg, kappa, yaw = geometry(P)
    ln = dict(x=np.ascontiguousarray(P[:, 0]), y=np.ascontiguousarray(P[:, 1]), yaw=yaw, kappa=kappa, seg=seg,
              L=float(seg.sum()))
    r = run_fast(ln, _S.get('grid') or Grid(track.gm), pp['v_max'], pp['a_lat'], pp['a_accel'], pp['a_brake'],
                 laps=laps, delay_s=delay, comp_delay=comp)
    return r, kappa, seg


def fitness(d, track, sc, comp, delay):
    lim = sc['lim']
    e = evaluate(track, d, lim, k_margin=K_MARGIN)
    if not e['feasible']:
        return 2000.0 + 1000 * (e['viol_corr'] + e['viol_kappa']), None
    P = e['P']
    r, kappa, seg = closed_loop(track, P, sc['pp'], comp, delay)
    viol = max(0.0, r['xte_max_m'] - XTE_MAX) + max(0.0, CLR_MIN - r['clearance_min_m']) \
        + (0 if r['laps_done'] >= 2 else 1.0)
    if viol > 0:
        return 1000.0 + 100 * viol, r
    return r['flying_lap_s'] + W_RIPPLE * ripple(kappa, seg), r


def _init(track_key, scen, comp, delay, seeds_xy):
    t = TRACKS[track_key]
    base = build_track(str(t['map']), str(t['path']), max_dev=t['max_dev'])
    tum = seeds_xy['tum']
    tt = track_from_xy(base.gm, tum[:, 0], tum[:, 1], base.ds, base.clear_m, base.max_dev, anchor=base.ref)
    _S.update(track=tt, base=base, grid=Grid(base.gm), scen=SCEN[scen], comp=comp, delay=delay, m=t['m'],
              seeds_xy=seeds_xy)


def offsets_of(tt, P):
    """Closed line P -> offsets on tt by nearest-point projection along tt's normals (for seeding)."""
    from scipy.spatial import cKDTree
    U, _ = resample_closed(P[:, 0], P[:, 1], 0.01)
    _, j = cKDTree(U).query(tt.ref)
    return np.sum((U[j] - tt.ref) * tt.nrm, axis=1)


def _ga(args):
    seed, variant, gens, pop_n = args
    tt, sc, comp, delay, m = _S['track'], _S['scen'], _S['comp'], _S['delay'], _S['m']
    rng = np.random.default_rng(seed)
    dec = Decoder(tt, m)
    p = GAParams(gens=gens, pop=pop_n, seed=seed)
    pop = [_smooth_random(rng, m) if i % 2 else rng.uniform(0, 1, m) for i in range(p.pop)]
    if variant == 'seeded':
        pop[0] = dec.genes_from_offsets(np.zeros(tt.n))                              # TUM line
        pop[1] = dec.genes_from_offsets(offsets_of(tt, _S['seeds_xy']['ga_open']))   # open-loop GA line
    pop = np.array(pop)

    def fit(g):
        return fitness(dec.offsets(g), tt, sc, comp, delay)[0]
    f = np.array([fit(g) for g in pop])
    hist = []
    for gen in range(p.gens):
        sigma = p.sigma0 + (p.sigma1 - p.sigma0) * gen / max(1, p.gens - 1)
        order = np.argsort(f)
        new = [pop[i].copy() for i in order[:p.elite]]
        while len(new) < p.pop:
            a = pop[min(rng.integers(0, p.pop, p.tour_k), key=lambda i: f[i])]
            b = pop[min(rng.integers(0, p.pop, p.tour_k), key=lambda i: f[i])]
            c1, c2 = a.copy(), b.copy()
            if rng.random() < p.p_cross:
                u = rng.random(m)
                beta = np.where(u <= 0.5, (2 * u) ** (1 / (p.eta_c + 1)), (1 / (2 * (1 - u))) ** (1 / (p.eta_c + 1)))
                c1 = 0.5 * ((1 + beta) * a + (1 - beta) * b)
                c2 = 0.5 * ((1 - beta) * a + (1 + beta) * b)
            for c in (c1, c2):
                mask = rng.random(m) < p.p_mut_gene
                c[mask] += rng.normal(0, sigma, mask.sum())
                if rng.random() < p.p_bump:
                    k0, w = rng.integers(0, m), rng.uniform(0.7, 3.0)
                    dist = np.minimum(np.abs(np.arange(m) - k0), m - np.abs(np.arange(m) - k0))
                    c += rng.normal(0, 2 * sigma) * np.exp(-0.5 * (dist / w) ** 2)
                np.clip(c, 0, 1, out=c)
                new.append(c)
        pop = np.array(new[:p.pop])
        f = np.array([fit(g) for g in pop])
        hist.append((gen, float(f.min()), float(np.median(f))))
    best = int(np.argmin(f))
    d = dec.offsets(pop[best])
    return dict(seed=seed, variant=variant, P=tt.ref + d[:, None] * tt.nrm, cost=float(f[best]), hist=np.array(hist))


def load_csv_line(csv):
    """Exported team-format line: points AND its own curvature column (what the car's PP uses). Re-computing the
    curvature from the CSV's x, y is wrong: they are rounded to 0.1 mm, and at 5 cm spacing that rounding alone puts
    ~0.1 1/m of noise on the curvature (12 Dec: the C line re-scored 16.6 s instead of its 14.9 s)."""
    g = np.genfromtxt(csv, delimiter=',', names=True)
    P = np.column_stack([g['x'], g['y']])
    seg = np.hypot(*np.diff(np.vstack([P, P[:1]]), axis=0).T)
    return dict(P=P, x=P[:, 0].copy(), y=P[:, 1].copy(), yaw=np.asarray(g['yaw'], float),
                kappa=np.asarray(g['curvature'], float), seg=seg, L=float(seg.sum()))


def judge(base, P, sc, comp, delay, grid, csv_line=None):
    """Every line judged the same way: open-loop score_polyline + closed-loop 3 laps on the re-sampled line.
    csv_line: a line loaded from an exported CSV -> its own curvature column is used (see load_csv_line)."""
    s = score_polyline(base, P, sc['lim'])
    if csv_line is not None:
        ln = csv_line
        v, lap = speed_profile(ln['kappa'], ln['seg'], sc['lim'])
        lim = sc['lim']
        kp = max(ln['kappa'].max() / lim.k_left, -ln['kappa'].min() / lim.k_right)
        s.update(lap=lap, kappa_pct=kp, ripple=ripple(ln['kappa'], ln['seg']),
                 feasible=bool(s['clearance_min'] >= base.clear_m - 0.01 and s['dev_max'] <= base.max_dev + 0.01
                               and kp <= 1.0 + 1e-3))
    else:
        U = s['U']
        ln = dict(x=U[:, 0].copy(), y=U[:, 1].copy(), yaw=None, kappa=s['kappa'], seg=s['seg'],
                  L=float(s['seg'].sum()))
        _, _, ln['yaw'] = geometry(U)
    r = run_fast(ln, grid, laps=3, delay_s=delay, comp_delay=comp, **{k: sc['pp'][k] for k in
                                                                       ('v_max', 'a_lat', 'a_accel', 'a_brake')})
    ok = (s['feasible'] and r['laps_done'] >= 3 and r['xte_max_m'] <= XTE_MAX and r['clearance_min_m'] >= CLR_MIN)
    return dict(planned_lap_s=round(s['lap'], 3), closed_loop_lap_s=None if r['flying_lap_s'] is None
                else round(r['flying_lap_s'], 3), xte_max_m=round(r['xte_max_m'], 3),
                clearance_min_m=round(r['clearance_min_m'], 3), pp_would_stop=r['would_stop'],
                open_loop_feasible=bool(s['feasible']), drivable=bool(ok),
                steer_use_pct=round(100 * s['kappa_pct'], 1), ripple=round(s['ripple'], 2))


def export_line(base, P, sc, out_csv):
    from run_all import export
    return export(base, P, sc['lim'], out_csv)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--track', default='technical', choices=list(TRACKS))
    ap.add_argument('--scenario', default='C', choices=list(SCEN))
    ap.add_argument('--comp', type=float, default=0.0, help='PP steer_delay_s (0 = car default)')
    ap.add_argument('--delay', type=float, default=0.26, help='actuation delay of the car model (s)')
    ap.add_argument('--seeds', type=int, default=3)
    ap.add_argument('--gens', type=int, default=200)
    ap.add_argument('--pop', type=int, default=60)
    ap.add_argument('--out', default=str(HERE / 'results_dga'))
    a = ap.parse_args()
    t = TRACKS[a.track]
    sc = SCEN[a.scenario]
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    tag = f'{a.track}_{a.scenario}_delay{int(round(a.delay * 100)):02d}_comp{int(round(a.comp * 100)):02d}'
    t0 = time.time()
    base = build_track(str(t['map']), str(t['path']), max_dev=t['max_dev'])
    tum_P, _ = tum_min_curv(base, 1.0653)
    ga_csv = t['res'] / f'ga_line_{sc["name"]}.csv'
    ga_line = load_csv_line(ga_csv)
    ga_P = ga_line['P']
    seeds_xy = dict(tum=tum_P, ga_open=ga_P)
    jobs = [(s + 1, v, a.gens, a.pop) for v in ('seeded', 'random') for s in range(a.seeds)]
    with Pool(2, initializer=_init, initargs=(a.track, a.scenario, a.comp, a.delay, seeds_xy)) as pool:
        runs = pool.map(_ga, jobs, chunksize=1)
    grid = Grid(base.gm)
    rows = {'driven / centerline': judge(base, base.ref, sc, a.comp, a.delay, grid),
            'TUM min curvature': judge(base, tum_P, sc, a.comp, a.delay, grid),
            'GA open loop (v2)': judge(base, ga_P, sc, a.comp, a.delay, grid, csv_line=ga_line)}
    for r in runs:
        r['judge'] = judge(base, r['P'], sc, a.comp, a.delay, grid)
    ok = [r for r in runs if r['judge']['drivable']]
    best = min(ok or runs, key=lambda r: (r['judge']['closed_loop_lap_s'] or 1e9) if r['judge']['drivable'] else 1e9)
    rows['delay-aware GA (best)'] = best['judge']
    exp = export_line(base, best['P'], sc, out / f'dga_line_{tag}.csv')
    summary = dict(track=a.track, scenario=sc['name'], delay_s=a.delay, pp_steer_delay_s=a.comp, pp=sc['pp'],
                   constraints=dict(xte_max_m=XTE_MAX, clearance_min_m=CLR_MIN), ga=dict(pop=a.pop, gens=a.gens),
                   lines=rows, best_variant=best['variant'], best_seed=best['seed'],
                   runs=[dict(seed=r['seed'], variant=r['variant'], **r['judge']) for r in runs],
                   export=exp, runtime_s=round(time.time() - t0, 1))
    (out / f'summary_{tag}.json').write_text(json.dumps(summary, indent=1))
    _plot(base, rows, dict(TUM=tum_P, GA_open=ga_P, DGA=best['P']), runs, out / f'dga_{tag}.png', tag)
    print(tag)
    for k, v in rows.items():
        print(f'  {k:24s} plan {v["planned_lap_s"]:7.3f}  closed {v["closed_loop_lap_s"]}  xte {v["xte_max_m"]:.3f} '
              f' clr {v["clearance_min_m"]:.3f}  stop {v["pp_would_stop"]}  drivable {v["drivable"]}')
    print('  runs', [(r['variant'][0], r['seed'], r['judge']['closed_loop_lap_s'], r['judge']['drivable'])
                     for r in runs])
    print('  runtime', summary['runtime_s'], 's')


def _plot(base, rows, lines, runs, png, tag):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    gm = base.gm
    h, w = gm.occ.shape
    ext = [gm.ox, gm.ox + w * gm.res, gm.oy, gm.oy + h * gm.res]
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(15, 5.5), gridspec_kw=dict(width_ratios=[2, 1]))
    a1.imshow(gm.occ, cmap='Greys', extent=ext, origin='upper', alpha=0.8)
    lo = base.ref + base.lo[:, None] * base.nrm
    hi = base.ref + base.hi[:, None] * base.nrm
    for b in (lo, hi):
        a1.plot(*np.vstack([b, b[:1]]).T, color='0.75', lw=0.8)
    names = dict(TUM='TUM min curvature', GA_open='GA open loop (v2)', DGA='delay-aware GA (best)')
    for k, c in (('TUM', 'tab:orange'), ('GA_open', 'tab:blue'), ('DGA', 'tab:green')):
        r = rows[names[k]]
        lab = f"{names[k]}: closed-loop {r['closed_loop_lap_s']} s" + ('' if r['drivable'] else ' (NOT drivable)')
        a1.plot(*np.vstack([lines[k], lines[k][:1]]).T, color=c, lw=1.4, label=lab)
    bb = np.vstack([lo, hi])
    a1.set_xlim(bb[:, 0].min() - 0.4, bb[:, 0].max() + 0.4)
    a1.set_ylim(bb[:, 1].min() - 0.4, bb[:, 1].max() + 0.4)
    a1.set_aspect('equal')
    a1.legend(fontsize=8, loc='upper right')
    a1.set_title(tag)
    for r in runs:
        hh = r['hist']
        ok = hh[:, 1] < 999
        a2.plot(hh[ok, 0], hh[ok, 1], ls='-' if r['variant'] == 'seeded' else '--', lw=1,
                label=f"{r['variant']} {r['seed']}")
    a2.set_xlabel('generation')
    a2.set_ylabel('best closed-loop fitness (s)')
    a2.legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(png, dpi=110)
    plt.close(fig)


if __name__ == '__main__':
    main()
