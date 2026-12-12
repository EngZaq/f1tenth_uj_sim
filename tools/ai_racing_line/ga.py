#!/usr/bin/env python3
"""Genetic algorithm for the minimum-lap-time racing line (AI course project). NumPy / SciPy only, no ROS.

Chromosome: M genes g_k in [0, 1], one per control point spread evenly around the track. Gene -> sideways offset
inside the corridor at that control point; a periodic cubic spline through the M offsets gives the offset at every
track point, so every individual is a smooth closed line.
Fitness (minimised): lap time of the car's Pure Pursuit speed rule on that line (line.speed_profile) + penalties
for leaving the corridor and for curvature beyond 85 % of the steering lock (per side).
Operators: tournament selection (k = 3), simulated binary crossover (SBX), Gaussian mutation with a decaying step,
elitism. Classical baselines on the SAME representation: shortest path and minimum curvature (L-BFGS-B).
"""
from dataclasses import dataclass

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.optimize import minimize

from line import evaluate


class Decoder:
    """genes (M,) in [0, 1] -> offsets (n,) at every track point."""

    def __init__(self, track, m=40):
        n = track.n
        self.n, self.m = n, m
        self.ck = np.round(np.linspace(0, n, m, endpoint=False)).astype(int)
        half = max(1, n // m // 2)
        # conservative corridor at each control point: tightest bound in its neighbourhood
        idx = (self.ck[:, None] + np.arange(-half, half + 1)[None, :]) % n
        self.clo = np.max(track.lo[idx], axis=1)
        self.chi = np.min(track.hi[idx], axis=1)
        bad = self.clo > self.chi
        mid = 0.5 * (self.clo + self.chi)
        self.clo[bad] = self.chi[bad] = mid[bad]
        self.t = np.concatenate([self.ck, [n]]).astype(float)
        self.ti = np.arange(n, dtype=float)

    def offsets(self, g):
        c = self.clo + np.clip(g, 0, 1) * (self.chi - self.clo)
        cs = CubicSpline(self.t, np.concatenate([c, c[:1]]), bc_type='periodic')
        return cs(self.ti)

    def genes_from_offsets(self, d):
        c = d[self.ck]
        w = np.maximum(self.chi - self.clo, 1e-9)
        return np.clip((c - self.clo) / w, 0, 1)


@dataclass
class GAParams:
    pop: int = 80
    gens: int = 250
    tour_k: int = 3
    p_cross: float = 0.9
    eta_c: float = 15.0          # SBX distribution index
    p_mut_gene: float = 0.08
    sigma0: float = 0.15         # mutation step (gene units), decays linearly to sigma1
    sigma1: float = 0.01
    p_bump: float = 0.5          # probability of a bump mutation per child
    elite: int = 2
    seed: int = 0
    seed_with_ref: bool = True   # one individual = the reference lap (the team's line)


def _smooth_random(rng, m, modes=4):
    k = np.arange(1, modes + 1)
    th = np.linspace(0, 2 * np.pi, m, endpoint=False)
    a = rng.normal(0, 1, modes) / k
    b = rng.normal(0, 1, modes) / k
    f = (a[:, None] * np.cos(k[:, None] * th) + b[:, None] * np.sin(k[:, None] * th)).sum(0)
    f = (f - f.min()) / max(np.ptp(f), 1e-9)
    lo, hi = sorted(rng.uniform(0, 1, 2))
    return lo + f * (hi - lo)


def run_ga(track, lim, p=GAParams(), m=40, log=None, w_ripple=0.0, k_margin=1.0, seed_offsets=None):
    """seed_offsets: offsets (n,) of a line to put in the first population (e.g. the TUM line = 0 when the track
    is re-referenced on it); None = the track's own reference (when p.seed_with_ref)."""
    rng = np.random.default_rng(p.seed)
    dec = Decoder(track, m)

    def fit(g):
        return evaluate(track, dec.offsets(g), lim, w_ripple=w_ripple, k_margin=k_margin)['cost']

    pop = [_smooth_random(rng, m) if i % 2 else rng.uniform(0, 1, m) for i in range(p.pop)]
    if p.seed_with_ref:
        pop[0] = dec.genes_from_offsets(np.zeros(track.n) if seed_offsets is None else seed_offsets)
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
            if rng.random() < p.p_cross:                       # SBX
                u = rng.random(m)
                beta = np.where(u <= 0.5, (2 * u) ** (1 / (p.eta_c + 1)), (1 / (2 * (1 - u))) ** (1 / (p.eta_c + 1)))
                c1 = 0.5 * ((1 + beta) * a + (1 - beta) * b)
                c2 = 0.5 * ((1 - beta) * a + (1 + beta) * b)
            for c in (c1, c2):
                mask = rng.random(m) < p.p_mut_gene              # point mutation
                c[mask] += rng.normal(0, sigma, mask.sum())
                if rng.random() < p.p_bump:                      # bump mutation: move a stretch of the line
                    k0, w = rng.integers(0, m), rng.uniform(0.7, 3.0)
                    dist = np.minimum(np.abs(np.arange(m) - k0), m - np.abs(np.arange(m) - k0))
                    c += rng.normal(0, 2 * sigma) * np.exp(-0.5 * (dist / w) ** 2)
                np.clip(c, 0, 1, out=c)
                new.append(c)
        pop = np.array(new[:p.pop])
        f = np.array([fit(g) for g in pop])
        best = int(np.argmin(f))
        hist.append((gen, float(f[best]), float(np.median(f))))
        if log and (gen % 25 == 0 or gen == p.gens - 1):
            log(f'  gen {gen:4d}  best {f[best]:.3f}  median {np.median(f):.3f}')
    best = int(np.argmin(f))
    d = dec.offsets(pop[best])
    return d, np.array(hist), dec


def classical(track, lim, kind, m=40):
    """Shortest path ('short') or minimum curvature ('mincurv') on the same representation (L-BFGS-B, from the
    reference lap). Penalties as the GA, so the result is feasible."""
    dec = Decoder(track, m)

    def obj(g):
        e = evaluate(track, dec.offsets(g), lim)
        pen = 1000 * e['viol_corr'] + 1000 * e['viol_kappa']
        if kind == 'short':
            return float(np.sum(e['seg'])) + pen
        return float(np.sum(e['kappa'] ** 2 * e['seg'])) + pen

    g0 = dec.genes_from_offsets(np.zeros(track.n))
    r = minimize(obj, g0, method='L-BFGS-B', bounds=[(0, 1)] * m, options=dict(maxiter=500))
    return dec.offsets(r.x)
