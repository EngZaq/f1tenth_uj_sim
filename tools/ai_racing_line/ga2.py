#!/usr/bin/env python3
"""GA v2 for the racing line (22 Dec): the GA of ga.py with four changes, made for the real car's tight tracks.

On 20 Dec the v1 GA (24 evenly spaced genes, random start, steering limit tightened to 97 %) found NO line within
the steering limit on the car's hairpin track, while the TUM minimum-curvature QP did. v2:
  1. Seeded population: the TUM line plus smooth random variations of it (SEED_FRAC of the population), the rest
     random, so the GA starts from a feasible line and searches for LAP TIME (TUM minimises curvature, not time).
  2. Curvature-weighted genes: control points placed by arc length weighted with (1 + W_K * |kappa| / kappa_max) of
     the seed line, so bends get more genes than straights.
  3. Memetic polish: after the GA, a (1 + 8) evolution strategy on the best individual with a shrinking step
     (local refinement; the GA does the global search).
  4. The steering limit is the plain 85 % rule inside the GA (k_margin 0.99, export checked with score_polyline).
Same fitness as v1: lap time of the car's own speed-profile rule (line.speed_profile) + a small smoothness term;
any infeasible line (corridor / steering) costs more than every feasible one (Deb's rule).
"""
from dataclasses import dataclass

import numpy as np
from scipy.interpolate import CubicSpline

from line import evaluate, geometry


class WeightedDecoder:
    """genes (M,) in [0, 1] -> offsets (n,) at every track point; control points denser where |kappa| is high."""

    def __init__(self, track, m, kappa, w_k=2.0):
        n = track.n
        self.n, self.m = n, m
        k = np.abs(kappa)
        dens = 1.0 + w_k * k / max(k.max(), 1e-6)
        cum = np.concatenate([[0], np.cumsum(dens)])[:-1]
        targets = np.linspace(0, cum[-1] + dens[-1], m, endpoint=False)
        ck = np.searchsorted(cum, targets).clip(0, n - 1)
        ck = np.unique(ck)
        self.ck, self.m = ck, len(ck)
        half = 2
        idx = (self.ck[:, None] + np.arange(-half, half + 1)[None, :]) % n
        self.clo = np.max(track.lo[idx], axis=1)
        self.chi = np.min(track.hi[idx], axis=1)
        bad = self.clo > self.chi
        mid = 0.5 * (self.clo + self.chi)
        self.clo[bad] = self.chi[bad] = mid[bad]
        self.t = np.concatenate([self.ck, [self.ck[0] + n]]).astype(float)
        self.ti = np.arange(n, dtype=float)
        self.ti = np.where(self.ti < self.ck[0], self.ti + n, self.ti)

    def offsets(self, g):
        c = self.clo + np.clip(g, 0, 1) * (self.chi - self.clo)
        cs = CubicSpline(self.t, np.concatenate([c, c[:1]]), bc_type='periodic')
        return cs(self.ti)

    def genes_from_offsets(self, d):
        c = d[self.ck]
        w = np.maximum(self.chi - self.clo, 1e-9)
        return np.clip((c - self.clo) / w, 0, 1)


@dataclass
class GA2Params:
    pop: int = 100
    gens: int = 400
    tour_k: int = 3
    p_cross: float = 0.9
    eta_c: float = 15.0
    p_mut_gene: float = 0.08
    sigma0: float = 0.12
    sigma1: float = 0.005
    p_bump: float = 0.5
    elite: int = 2
    seed: int = 0
    seed_frac: float = 0.3       # share of the first population = the seed line + smooth variations of it
    seed_sigma: float = 0.06     # size of those variations (gene units)
    w_k: float = 2.0             # control-point density weight on |kappa| of the seed line
    polish_iters: int = 300      # (1 + 8)-ES iterations on the best individual after the GA
    polish_lambda: int = 8


def _smooth_random(rng, m, modes=4):
    k = np.arange(1, modes + 1)
    th = np.linspace(0, 2 * np.pi, m, endpoint=False)
    a = rng.normal(0, 1, modes) / k
    b = rng.normal(0, 1, modes) / k
    f = (a[:, None] * np.cos(k[:, None] * th) + b[:, None] * np.sin(k[:, None] * th)).sum(0)
    f = (f - f.min()) / max(np.ptp(f), 1e-9)
    lo, hi = sorted(rng.uniform(0, 1, 2))
    return lo + f * (hi - lo)


def run_ga2(track, lim, p=GA2Params(), m=48, log=None, w_ripple=0.05, k_margin=0.99, seed_offsets=None):
    """track: re-referenced on the seed line (offset 0 = the seed) unless seed_offsets is given.
    -> (offsets (n,), history [(gen, best, median)], decoder, polish history)."""
    rng = np.random.default_rng(p.seed)
    d_seed = np.zeros(track.n) if seed_offsets is None else seed_offsets
    _, kappa0, _ = geometry(track.ref + d_seed[:, None] * track.nrm)
    dec = WeightedDecoder(track, m, kappa0, p.w_k)
    m = dec.m

    def fit(g):
        return evaluate(track, dec.offsets(g), lim, w_ripple=w_ripple, k_margin=k_margin)['cost']

    g_seed = dec.genes_from_offsets(d_seed)
    n_seed = max(1, int(p.seed_frac * p.pop))
    pop = [g_seed.copy()]
    while len(pop) < n_seed:
        pop.append(np.clip(g_seed + p.seed_sigma * (2 * _smooth_random(rng, m, 6) - 1), 0, 1))
    while len(pop) < p.pop:
        pop.append(_smooth_random(rng, m) if len(pop) % 2 else rng.uniform(0, 1, m))
    pop = np.array(pop)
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
        best = int(np.argmin(f))
        hist.append((gen, float(f[best]), float(np.median(f))))
        if log and (gen % 50 == 0 or gen == p.gens - 1):
            log(f'  gen {gen:4d}  best {f[best]:.3f}  median {np.median(f):.3f}')
    # memetic polish: (1 + lambda)-ES with a shrinking, success-adapted step
    g = pop[int(np.argmin(f))].copy()
    fg = float(f.min())
    step, ph = 0.02, []
    for it in range(p.polish_iters):
        kids = np.clip(g[None, :] + rng.normal(0, step, (p.polish_lambda, m)), 0, 1)
        fk = np.array([fit(k) for k in kids])
        j = int(np.argmin(fk))
        if fk[j] < fg:
            g, fg = kids[j], float(fk[j])
            step = min(step * 1.3, 0.05)
        else:
            step = max(step * 0.85, 1e-4)
        ph.append(fg)
    if log:
        log(f'  polish: {hist[-1][1]:.3f} -> {fg:.3f}')
    return dec.offsets(g), np.array(hist), dec, np.array(ph)
