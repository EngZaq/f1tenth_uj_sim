#!/usr/bin/env python3
"""Local planner core (M5): candidate paths around obstacles, in the Frenet frame.
NumPy only, no ROS.

A candidate is a sideways offset d(s) from the global route: start at the car's
current offset d0, move smoothly to a target offset d1 over a length L, then hold d1
(and later come back). The shape is a quintic "smoothstep", so the offset, its slope
AND its curvature are continuous: the steering never has to jump.
"""
import numpy as np


def quintic_offset(d0, d1, L, s):
    """F10: smooth sideways shift from d0 (at s=0) to d1 (at s=L).

    d(s) = d0 + (d1 - d0) * (10u^3 - 15u^4 + 6u^5),  u = s / L clipped to [0, 1].
    Slope and second derivative are 0 at both ends, so the path joins the route
    (and the held offset) without a kink or a steering jump.
    Returns (d, dd_ds, d2d_ds2) for s (scalar or array). Before 0: d0; after L: d1.
    Peak |d''| = 5.7735 * |d1 - d0| / L^2 (at u = 0.211 and 0.789).
    """
    if L <= 0:
        raise ValueError("L must be > 0")
    s = np.asarray(s, dtype=float)
    u = np.clip(s / L, 0.0, 1.0)
    inside = (s > 0) & (s < L)
    dd = d1 - d0
    d = d0 + dd * (10 * u**3 - 15 * u**4 + 6 * u**5)
    d1s = np.where(inside, dd * (30 * u**2 - 60 * u**3 + 30 * u**4) / L, 0.0)
    d2s = np.where(inside, dd * (60 * u - 180 * u**2 + 120 * u**3) / L**2, 0.0)
    return d, d1s, d2s


def min_shift_length(delta_d, kappa_max):
    """Shortest L for which a shift of delta_d stays within curvature kappa_max on a
    straight route: 5.7735 |delta_d| / L^2 <= kappa_max."""
    if kappa_max <= 0:
        raise ValueError("kappa_max must be > 0")
    return float(np.sqrt(5.7735 * abs(delta_d) / kappa_max))


def make_candidates(path, s0, d0, offsets, L, hold, ds=0.1, L_back=None):
    """F11: one candidate per target offset, sampled every ds along the route.

    Each candidate, measured from the car at s0 (offset d0):
      [0, L]               shift d0 -> target   (quintic)
      [L, L+hold]          hold target          (pass the obstacle)
      [L+hold, L+hold+Lb]  shift target -> 0    (quintic, back to the route)
    Lb = L_back (default L). offsets: 1-D array of target offsets (m, + = left).
    Returns dict with
      s   (n,)    absolute route s (not wrapped; frenet_core wraps on a closed path)
      d   (k, n)  offset of each candidate,   d1, d2: its first/second derivative
      x, y (k, n) world points (path frame)
      offsets (k,)
    Candidate with target 0 = "stay on / return to the line".
    """
    if L <= 0 or hold < 0 or ds <= 0:
        raise ValueError("need L > 0, hold >= 0, ds > 0")
    Lb = L if L_back is None else L_back
    if Lb <= 0:
        raise ValueError("L_back must be > 0")
    from frenet_core import sd_to_xy
    offsets = np.atleast_1d(np.asarray(offsets, dtype=float))
    total = L + hold + Lb
    u = np.arange(0.0, total + ds / 2, ds)                 # distance ahead of the car
    k, n = offsets.size, u.size
    d = np.empty((k, n)); d1 = np.empty((k, n)); d2 = np.empty((k, n))
    out_ = u <= L + hold
    for j, tgt in enumerate(offsets):                      # loop over a handful of candidates
        a = quintic_offset(d0, tgt, L, u)
        b = quintic_offset(tgt, 0.0, Lb, u - (L + hold))
        for arr, i in ((d, 0), (d1, 1), (d2, 2)):
            arr[j] = np.where(out_, a[i], b[i])
    s = s0 + u
    x, y = sd_to_xy(path, np.broadcast_to(s, d.shape), d)
    return {"s": s, "d": d, "d1": d1, "d2": d2, "x": np.asarray(x), "y": np.asarray(y),
            "offsets": offsets}


WHEELBASE = 0.33   # m


def kappa_max_from_steer(delta_max, wheelbase=WHEELBASE):
    """Largest curvature (1/m) the car can follow: tan(delta_max) / wheelbase."""
    if not (0 < delta_max < np.pi / 2):
        raise ValueError("delta_max must be in (0, pi/2)")
    return float(np.tan(delta_max) / wheelbase)


def path_curvature(x, y):
    """F12a: signed curvature (1/m, + = turning left) along polylines.

    x, y: (n,) or (k, n) world points, evenly or unevenly spaced (n >= 3).
    kappa = (x' y'' - y' x'') / (x'^2 + y'^2)^1.5 with derivatives over the
    point index (np.gradient); this is parameter-independent, so spacing does not matter.
    """
    x, y = np.atleast_2d(np.asarray(x, float)), np.atleast_2d(np.asarray(y, float))
    if x.shape[-1] < 3:
        raise ValueError("need at least 3 points")
    dx, dy = np.gradient(x, axis=-1), np.gradient(y, axis=-1)
    ddx, ddy = np.gradient(dx, axis=-1), np.gradient(dy, axis=-1)
    den = (dx * dx + dy * dy) ** 1.5
    k = np.where(den > 1e-12, (dx * ddy - dy * ddx) / np.where(den > 1e-12, den, 1.0), 0.0)
    return k if np.ndim(x) > 1 and x.shape[0] > 1 else k[0]


def feasible(cands, kappa_max, margin=0.0):
    """F12b: which candidates the car can steer.

    A candidate is feasible if its largest |curvature| <= kappa_max * (1 - margin).
    Returns (ok (k,) bool, peak (k,) largest |curvature| per candidate).
    """
    if kappa_max <= 0:
        raise ValueError("kappa_max must be > 0")
    k = np.atleast_2d(path_curvature(cands["x"], cands["y"]))
    peak = np.max(np.abs(k), axis=1)
    return peak <= kappa_max * (1.0 - margin), peak


def relevant_obstacles(s, d, r, max_abs_d):
    """F13a: keep only obstacles that can be on the track: |d| <= max_abs_d.

    The detector sometimes reports a short piece of wall as an obstacle
    (N2 sim check, 2 Dec: d = -0.78 and -0.63 m, outside the track). Those must not
    make the car swerve. Returns a boolean mask over the obstacles.
    """
    d = np.atleast_1d(np.asarray(d, float))
    return np.abs(d) <= max_abs_d


def collides(cands, obs_x, obs_y, obs_r, half_width=0.155, margin=0.10):
    """F13b: which candidates pass too close to an obstacle.

    A candidate collides if any of its points comes within
    obs_r + half_width + margin of an obstacle centre (car body as a disc of the
    car's half-width around the path; margin for tracking and steering error).
    Distances are in world coordinates (exact, also in corners).
    Returns (hit (k,) bool, clearance (k,) m) where clearance = smallest
    (distance - obs_r - half_width) over the candidate; +inf if there are no obstacles.
    """
    obs_x = np.atleast_1d(np.asarray(obs_x, float))
    obs_y = np.atleast_1d(np.asarray(obs_y, float))
    obs_r = np.broadcast_to(np.asarray(obs_r, float), obs_x.shape)
    x, y = np.atleast_2d(cands["x"]), np.atleast_2d(cands["y"])
    k = x.shape[0]
    if obs_x.size == 0:
        return np.zeros(k, bool), np.full(k, np.inf)
    dist = np.hypot(x[:, :, None] - obs_x[None, None, :], y[:, :, None] - obs_y[None, None, :])
    gap = dist - obs_r[None, None, :] - half_width                 # (k, n, m) free space
    clearance = gap.min(axis=(1, 2))
    return clearance < margin, clearance
