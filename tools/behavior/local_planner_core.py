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
