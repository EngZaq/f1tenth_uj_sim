#!/usr/bin/env python3
"""Follow-the-Gap core (M3). NumPy only, no ROS, no loops over beams.

Index convention: index 0 is the rightmost beam kept (LaserScan angle_min side);
angle of kept beam i = angle_min + (i0 + i) * inc, where i0 comes from preprocess().
"""
import numpy as np


def preprocess(ranges, angle_min, inc, fov_deg, max_range, smooth_n=1, no_return_free=True):
    """F1: keep the front field of view, fix bad beams, smooth.

    Returns (r, i0): r = cleaned ranges of the kept beams (float array),
    i0 = index in the original scan of the first kept beam.
    Bad beams: NaN or <= 0 -> 0.0 (treated as blocked).
    No return (+inf): no_return_free=True -> max_range (free, sim, decision 001);
    False -> 0.0 (unknown = blocked, the team's car rule, decision 006).
    Everything is clipped to [0, max_range]. smooth_n: moving-average window
    (made odd; <= 1 means no smoothing); edges are padded with the edge value.
    """
    r = np.asarray(ranges, dtype=float)
    if r.size == 0 or inc <= 0:
        return np.zeros(0), 0
    angles = angle_min + np.arange(r.size) * inc
    keep = np.abs(angles) <= np.radians(fov_deg) / 2.0
    if not keep.any():
        return np.zeros(0), 0
    idx = np.flatnonzero(keep)
    i0, i1 = int(idx[0]), int(idx[-1])
    r = r[i0:i1 + 1].copy()

    r[np.isposinf(r)] = max_range if no_return_free else 0.0
    r[np.isnan(r) | (r <= 0)] = 0.0
    r = np.clip(r, 0.0, max_range)

    n = max(1, int(smooth_n))
    if n % 2 == 0:
        n += 1
    if n > 1 and r.size > 1:
        # Average over valid (> 0) neighbours only; blocked beams stay exactly 0.
        # A plain average smears the zeros into their neighbours and makes fake
        # near points (e.g. 0.18 m) that blow up the bubble (decision 006).
        valid = (r > 0).astype(float)
        k = np.ones(n)
        num = np.convolve(np.pad(r * valid, n // 2, mode="edge"), k, mode="valid")
        den = np.convolve(np.pad(valid, n // 2, mode="edge"), k, mode="valid")
        r = np.where(valid > 0, num / np.maximum(den, 1.0), 0.0)
    return r, i0


def apply_bubble(r, inc, car_radius):
    """F2: zero the beams around the closest point so the car never aims at a
    gap it cannot fit through.

    Closest point = smallest range > 0 (zeros are already blocked).
    Half-width in beams = ceil(atan(car_radius / d) / inc).
    Returns a new array; the input is not changed. No positive beam -> copy unchanged.
    """
    r = np.asarray(r, dtype=float).copy()
    pos = r > 0
    if r.size == 0 or not pos.any() or inc <= 0:
        return r
    i = int(np.argmin(np.where(pos, r, np.inf)))
    d = r[i]
    half = int(np.ceil(np.arctan2(car_radius, d) / inc))
    r[max(0, i - half):i + half + 1] = 0.0
    return r


def extend_disparities(r, inc, half_width, threshold):
    """F2b: at every corner edge (neighbour beams differ by > threshold m), copy the
    NEARER range over the beams on the far side, as many as cover `half_width` at
    that distance (ceil(atan(half_width / near) / inc)). Only lowers ranges.

    Why: the deepest beam of a gap is usually right at the edge of a corner; aiming
    there makes the car clip the corner. After this step, beams within one
    half-width of an edge look as close as the edge itself.
    Loops over edges (a handful per scan), not over beams. Returns a new array.
    """
    r = np.asarray(r, dtype=float)
    out = r.copy()
    if r.size < 2 or inc <= 0:
        return out
    jumps = np.flatnonzero(np.abs(np.diff(r)) > threshold)
    for i in jumps:
        near = min(r[i], r[i + 1])
        if near <= 0:
            continue
        n = int(np.ceil(np.arctan2(half_width, near) / inc))
        if r[i + 1] > r[i]:                      # far side has higher indices
            sl = slice(i + 1, min(r.size, i + 1 + n))
        else:                                    # far side has lower indices
            sl = slice(max(0, i - n + 1), i + 1)
        out[sl] = np.minimum(out[sl], near)
    return out


def max_gap(r, min_free):
    """F3: start and end index (inclusive) of the longest run of beams with
    range > min_free. Ties: the first run (rightmost). None if no free beam.
    """
    free = np.asarray(r, dtype=float) > min_free
    if not free.any():
        return None
    edges = np.diff(np.concatenate(([0], free.astype(np.int8), [0])))
    starts = np.flatnonzero(edges == 1)
    ends = np.flatnonzero(edges == -1) - 1
    k = int(np.argmax(ends - starts))
    return int(starts[k]), int(ends[k])


def aim_index(r, start, end, mode="farthest", tol=0.05):
    """F4: index of the beam to aim at inside the gap [start, end] (inclusive).

    mode "centre":   middle of the gap (safe, may be slow in corners).
    mode "farthest": deepest point of the gap. All beams within `tol` m of the
                     deepest range count as equally deep, and their middle one is
                     taken, so a flat run of max_range beams gives its centre,
                     not its right edge.
    """
    if mode not in ("farthest", "centre"):
        raise ValueError(f"unknown mode {mode!r}")
    r = np.asarray(r, dtype=float)
    start, end = int(start), int(end)
    if r.size == 0 or start < 0 or end >= r.size or start > end:
        raise ValueError("gap out of range")
    if mode == "centre":
        return (start + end) // 2
    seg = r[start:end + 1]
    deep = np.flatnonzero(seg >= seg.max() - tol)
    return start + int(deep[deep.size // 2])


def steer_from_index(i, angle_min, inc, max_steer):
    """F5: steering angle (rad) that points the car at scan beam i.

    i is the index in the ORIGINAL scan (node passes i0 + aim index).
    angle = angle_min + i * inc, then clamped to [-max_steer, +max_steer].
    ROS convention: + = left, for both the beam angle and the steering angle.
    """
    if max_steer <= 0:
        raise ValueError("max_steer must be > 0")
    angle = float(angle_min + int(i) * inc)
    return float(np.clip(angle, -max_steer, max_steer))


def speed_rule(steer, closest, v_min, v_max, stop_dist, slow_dist, max_steer):
    """F6: forward speed (m/s) from the steering angle and the closest obstacle.

    - closest < stop_dist (or NaN / <= 0, i.e. unknown or blocked) -> 0.0 (stop)
    - turn cap:     v_max at steer 0, falling linearly to v_min at |steer| = max_steer
    - distance cap: v_min at stop_dist, rising linearly to v_max at slow_dist
    Result = the smaller cap, never below v_min while moving.
    """
    if not (0 <= v_min <= v_max):
        raise ValueError("need 0 <= v_min <= v_max")
    if not (0 < stop_dist < slow_dist):
        raise ValueError("need 0 < stop_dist < slow_dist")
    if max_steer <= 0:
        raise ValueError("max_steer must be > 0")
    c = float(closest)
    if np.isnan(c) or c <= 0 or c < stop_dist:
        return 0.0
    turn = min(abs(float(steer)) / max_steer, 1.0)
    v_turn = v_max - (v_max - v_min) * turn
    near = min((c - stop_dist) / (slow_dist - stop_dist), 1.0)
    v_dist = v_min + (v_max - v_min) * near
    return float(min(v_turn, v_dist))


# --------------------------------------------------------------------------- N1
from dataclasses import dataclass  # noqa: E402


@dataclass
class FtgParams:
    """Every field becomes a ROS parameter of ftg_node with the same name."""
    fov_deg: float = 180.0      # front field of view used
    max_range: float = 10.0     # m, inf / far beams clipped to this
    smooth_n: int = 5           # beams, moving-average window
    car_radius: float = 0.25    # m, bubble radius (half-width 0.155 + margin)
    min_free: float = 1.0       # m, beam counts as free beyond this
    aim_mode: str = "centre"    # "centre" or "farthest" (farthest stalls on the team track, decision 003)
    aim_tol: float = 0.05       # m, see aim_index
    max_steer: float = 0.10     # rad, car limit
    v_min: float = 0.5          # m/s
    v_max: float = 1.0          # m/s
    stop_dist: float = 0.4      # m
    slow_dist: float = 2.0      # m
    path_half_width: float = 0.20  # m, half-width of the straight corridor ahead that counts for speed
    disparity_threshold: float = 0.3  # m, range jump that marks a corner edge (0 = off)
    disparity_half_width: float = 0.25  # m, how far an edge is extended (half-width + margin)
    no_return_free: bool = True  # inf beam = free (sim) or blocked (car, decision 006)


@dataclass
class FtgResult:
    steer: float        # rad, + = left
    speed: float        # m/s, 0 = stop
    aim: int            # aim beam index in the ORIGINAL scan, -1 if none
    gap: tuple          # (start, end) in the ORIGINAL scan, () if none
    closest: float      # m, forward distance to the nearest point inside the car's path, 0 if blocked/unknown


def ftg_step(ranges, angle_min, inc, p):
    """One scan -> one command: F1 ... F6 in order. No ROS.

    Speed uses the forward distance to the nearest point inside the car's straight
    path (|y| <= path_half_width), not every beam ahead: walls beside the path, and
    the wall at the side of a corner, do not stop the car (decision 003).
    No usable beam or no free gap -> speed 0, steer 0.
    """
    r, i0 = preprocess(ranges, angle_min, inc, p.fov_deg, p.max_range, p.smooth_n,
                       p.no_return_free)
    if r.size == 0:
        return FtgResult(0.0, 0.0, -1, (), 0.0)
    ang = angle_min + (i0 + np.arange(r.size)) * inc
    x, y = r * np.cos(ang), r * np.sin(ang)
    in_path = (r > 0) & (x > 0) & (np.abs(y) <= p.path_half_width)
    if not (r > 0).any():
        return FtgResult(0.0, 0.0, -1, (), 0.0)
    closest = float(x[in_path].min()) if in_path.any() else p.max_range
    if p.disparity_threshold > 0:
        r = extend_disparities(r, inc, p.disparity_half_width, p.disparity_threshold)
    gap = max_gap(apply_bubble(r, inc, p.car_radius), p.min_free)
    if gap is None:
        return FtgResult(0.0, 0.0, -1, (), closest)
    s, e = gap
    a = aim_index(r, s, e, p.aim_mode, p.aim_tol)
    steer = steer_from_index(i0 + a, angle_min, inc, p.max_steer)
    speed = speed_rule(steer, closest, p.v_min, p.v_max, p.stop_dist, p.slow_dist, p.max_steer)
    return FtgResult(steer, speed, i0 + a, (i0 + s, i0 + e), closest)
