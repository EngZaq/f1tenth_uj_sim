#!/usr/bin/env python3
"""Racing line geometry, speed profile and lap time. NumPy / SciPy only, no ROS.

The speed profile is the SAME rule the car's pure_pursuit_driver.py uses (speed_profile()):
  v = min(v_max, sqrt(a_lat / |kappa|)), then a forward pass (acceleration) and a backward pass (braking) around
  the closed loop; lap = sum(seg / mean speed of the segment).
So a lap time computed here is the lap the car's Pure Pursuit would PLAN on the same line with the same limits.
Two additions, both optional: braking can depend on speed (measured fits a = a0 + a1 v, 6 Dec brake tests), and
the passes are done exactly in two sweeps starting at the slowest point instead of iterating to convergence
(checked equal to the car's loop in selftest()).
"""
import math
from dataclasses import dataclass

import numpy as np
from scipy.interpolate import CubicSpline


@dataclass
class Limits:
    v_max: float = 1.0          # m/s  (car PP v_max_mps)
    a_lat: float = 1.5          # m/s^2 (car PP a_lat_mps2 default; NOT measured on the car yet)
    a_accel: float = 0.5        # m/s^2 (car PP a_accel_mps2 default)
    a_brake: float = 1.0        # m/s^2 (car PP a_brake_mps2 default) ...
    a_brake_slope: float = 0.0  # ... + a_brake_slope * v  (6 Dec fits: 5 A 0.43 + 0.73 v, 15 A 0.89 + 0.68 v)
    k_left: float = 1.1897      # 1/m max LEFT curvature (85 % of 0.349 rad lock, wheelbase 0.26; race_path)
    k_right: float = 1.0653     # 1/m max RIGHT curvature (85 % of 0.315 rad lock)
    gg: bool = False            # True = friction ellipse ("g-g diagram"): grip used for cornering is not available
                                # for braking / accelerating (race-car model, Heilmeier 2019 / Kapania 2016).
                                # False = the car's PP rule (lateral and longitudinal limits independent).

    def brake(self, v):
        return self.a_brake + self.a_brake_slope * v


def offsets_to_points(track, d):
    return track.ref + d[:, None] * track.nrm


def geometry(P):
    """Closed polyline P (n,2) -> (seg (n,) length i -> i+1, kappa (n,) signed, + = left, yaw (n,))."""
    Q = np.vstack([P, P[:1]])
    seg = np.hypot(*np.diff(Q, axis=0).T)
    t = np.concatenate([[0], np.cumsum(seg)])
    cs = CubicSpline(t, Q, bc_type='periodic')
    d1, d2 = cs(t[:-1], 1), cs(t[:-1], 2)
    den = np.maximum((d1[:, 0] ** 2 + d1[:, 1] ** 2) ** 1.5, 1e-12)
    kappa = (d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0]) / den
    yaw = np.arctan2(d1[:, 1], d1[:, 0])
    return seg, kappa, yaw


def _gg(ay, a_max_lat):
    """Share of the longitudinal limit left when ay of the lateral grip is used (friction ellipse)."""
    r = ay / a_max_lat
    return math.sqrt(1.0 - r * r) if r < 1.0 else 0.0


def speed_profile_gg(kappa, seg, lim):
    """Like speed_profile, but on a friction ellipse: at speed v on curvature kappa the car uses
    ay = v^2 |kappa| of its lateral grip, and only a_long * sqrt(1 - (ay / a_lat)^2) is left to brake or
    accelerate. This is what makes a race car brake in a straight line before the corner, turn in, and only
    open the throttle as the steering unwinds. Passes repeated until nothing changes (each pass is monotone)."""
    n = len(kappa)
    ak = np.abs(kappa)
    vlat = np.minimum(lim.v_max, np.sqrt(lim.a_lat / np.maximum(ak, 1e-4)))
    v = vlat.tolist()
    k = ak.tolist()
    sg = seg.tolist()
    al = lim.a_lat
    for _ in range(20):
        changed = False
        i0 = int(np.argmin(v))
        for m in range(n):                # forward: acceleration with the grip that cornering leaves
            i = (i0 + m) % n
            j = (i + 1) % n
            kk = max(k[i], k[j])          # tighter end of the step, at the faster (end) speed: 3 fixed-point steps
            lim_v = v[i]
            for _r in range(3):
                lim_v = math.sqrt(v[i] * v[i] + 2.0 * lim.a_accel * _gg(lim_v * lim_v * kk, al) * sg[i])
            if lim_v < v[j] - 1e-9:
                v[j] = lim_v
                changed = True
        i0 = int(np.argmin(v))
        for m in range(n):                # backward: braking with the grip that cornering leaves
            j = (i0 - m) % n
            i = (j - 1) % n
            kk = max(k[i], k[j])
            lim_v = v[j]
            for _r in range(3):
                lim_v = math.sqrt(v[j] * v[j] + 2.0 * lim.brake(v[j]) * _gg(lim_v * lim_v * kk, al) * sg[i])
            if lim_v < v[i] - 1e-9:
                v[i] = lim_v
                changed = True
        if not changed:
            break
    v = np.asarray(v)
    vv = 0.5 * (v + np.roll(v, -1))
    return v, float(np.sum(seg / np.maximum(vv, 1e-3)))


def speed_profile(kappa, seg, lim):
    """Exact closed-loop forward / backward passes. Returns (v (n,), lap_time_s)."""
    if lim.gg:
        return speed_profile_gg(kappa, seg, lim)
    n = len(kappa)
    vlat = np.minimum(lim.v_max, np.sqrt(lim.a_lat / np.maximum(np.abs(kappa), 1e-4)))
    v = vlat.tolist()
    sg = seg.tolist()
    a_acc2 = 2.0 * lim.a_accel
    b0, b1 = lim.a_brake, lim.a_brake_slope
    for _ in range(3):                    # 2 sweeps are exact from the slowest point; 3rd = safety, no-op
        changed = False
        i0 = int(np.argmin(v))
        for k in range(n):                # forward: acceleration
            i = (i0 + k) % n
            j = (i + 1) % n
            lim_v = math.sqrt(v[i] * v[i] + a_acc2 * sg[i])
            if lim_v < v[j] - 1e-12:
                v[j] = lim_v
                changed = True
        i0 = int(np.argmin(v))
        for k in range(n):                # backward: braking (speed-dependent decel at the slower end)
            j = (i0 - k) % n
            i = (j - 1) % n
            lim_v = math.sqrt(v[j] * v[j] + 2.0 * (b0 + b1 * v[j]) * sg[i])
            if lim_v < v[i] - 1e-12:
                v[i] = lim_v
                changed = True
        if not changed:
            break
    v = np.asarray(v)
    vv = 0.5 * (v + np.roll(v, -1))
    return v, float(np.sum(seg / np.maximum(vv, 1e-3)))


def grip_use(v, kappa, seg, lim):
    """Per step i -> i+1: (ax / a_long)^2 + (ay / a_lat)^2 with ay at the tighter end (friction-ellipse use)."""
    vj = np.roll(v, -1)
    ax = (vj ** 2 - v ** 2) / (2 * np.maximum(seg, 1e-9))
    ay = np.maximum(v ** 2 * np.abs(kappa), vj ** 2 * np.abs(np.roll(kappa, -1)))
    along = np.where(ax >= 0, lim.a_accel, lim.brake(np.maximum(v, vj)))
    return (ax / along) ** 2 + (ay / lim.a_lat) ** 2


def car_speed_profile(kappa, seg, v_max, a_lat, a_accel, a_brake):
    """Verbatim rule of the car's pure_pursuit_driver.speed_profile (closed path), for the self-test."""
    n = len(kappa)
    v = np.minimum(v_max, np.sqrt(a_lat / np.maximum(np.abs(kappa), 1e-4)))
    for _ in range(200):
        old = v.copy()
        for i in range(n):
            j = (i + 1) % n
            v[j] = min(v[j], math.sqrt(v[i] ** 2 + 2 * a_accel * seg[i]))
        for i in range(n - 1, -1, -1):
            j = (i + 1) % n
            v[i] = min(v[i], math.sqrt(v[j] ** 2 + 2 * a_brake * seg[i]))
        if np.max(np.abs(v - old)) < 1e-9:
            break
    vv = 0.5 * (v + np.roll(v, -1))
    return v, float(np.sum(seg / np.maximum(vv, 1e-3)))


def ripple(kappa, seg):
    """Integral of (dkappa/ds)^2 ds around the loop [1/m^3 * m]: how much the steering has to move."""
    dk = np.diff(np.append(kappa, kappa[0])) / np.maximum(seg, 1e-6)
    return float(np.sum(dk ** 2 * seg))


def evaluate(track, d, lim, w_corr=1000.0, w_kappa=1000.0, w_ripple=0.0, k_margin=1.0):
    """Offsets d (n,) -> dict(lap, cost, v, kappa, seg, yaw, P, viol_corr, viol_kappa, ripple, feasible).
    w_ripple: smoothness weight, cost += w_ripple * ripple (s per unit of ripple). k_margin < 1 tightens the
    steering limit inside the optimiser so the exported (re-sampled) line keeps its margin."""
    P = offsets_to_points(track, d)
    seg, kappa, yaw = geometry(P)
    v, lap = speed_profile(kappa, seg, lim)
    vc = float(np.sum(np.maximum(track.lo - d, 0) + np.maximum(d - track.hi, 0)) * track.ds)
    over = np.maximum(kappa - k_margin * lim.k_left, 0) + np.maximum(-kappa - k_margin * lim.k_right, 0)
    vk = float(np.sum(over * seg))
    feasible = vc < 1e-6 and vk < 1e-9
    # constraint handling (Deb's rule): any infeasible line costs more than any feasible one
    rp = ripple(kappa, seg)
    cost = (lap + w_ripple * rp) if feasible else 1000.0 + w_corr * vc + w_kappa * vk
    return dict(lap=lap, cost=cost, ripple=rp, v=v, kappa=kappa, seg=seg, yaw=yaw, P=P,
                viol_corr=vc, viol_kappa=vk, kappa_pct=(max(kappa.max() / lim.k_left, -kappa.min() / lim.k_right)),
                feasible=feasible)


def score_polyline(track, P, lim, anchor=None, tol=0.01):
    """Representation-free check of ANY closed line P (n, 2) against the original corridor rules: wall clearance
    >= track.clear_m, distance to the driven lap <= track.max_dev, curvature within the per-side limits. Used for
    the final table so the GA and the TUM line are judged by the same yardstick."""
    from track import dev_from, resample_closed
    U, L = resample_closed(P[:, 0], P[:, 1], 0.05)
    seg, kappa, yaw = geometry(U)
    v, lap = speed_profile(kappa, seg, lim)
    clr = track.gm.clear(U[:, 0], U[:, 1])
    dev = dev_from(track.ref if anchor is None else anchor, U[:, 0], U[:, 1])
    kp = max(kappa.max() / lim.k_left, -kappa.min() / lim.k_right)
    ok = bool(clr.min() >= track.clear_m - tol and dev.max() <= track.max_dev + tol and kp <= 1.0 + 1e-3)
    return dict(lap=lap, length=L, v=v, kappa=kappa, seg=seg, U=U, clearance_min=float(clr.min()),
                ripple=ripple(kappa, seg),
                dev_max=float(dev.max()), kappa_pct=float(kp), feasible=ok,
                v_mean=float(L / lap), v_peak=float(v.max()))


def selftest():
    rng = np.random.default_rng(0)
    for _ in range(5):
        n = 300
        th = np.linspace(0, 2 * np.pi, n, endpoint=False)
        r = 3 + 0.8 * np.sin(3 * th) + 0.2 * rng.standard_normal() * np.cos(5 * th)
        P = np.column_stack([r * np.cos(th) * 1.5, r * np.sin(th)])
        seg, kappa, _ = geometry(P)
        for vm, al, aa, ab in [(1.0, 1.5, 0.5, 1.0), (3.0, 4.0, 2.0, 2.5), (2.0, 1.5, 0.5, 1.0)]:
            v1, l1 = speed_profile(kappa, seg, Limits(vm, al, aa, ab))
            v2, l2 = car_speed_profile(kappa, seg, vm, al, aa, ab)
            assert np.max(np.abs(v1 - v2)) < 1e-9 and abs(l1 - l2) < 1e-9, (np.max(np.abs(v1 - v2)), l1, l2)
    # circle radius R: curvature 1/R
    th = np.linspace(0, 2 * np.pi, 400, endpoint=False)
    seg, kappa, _ = geometry(np.column_stack([2 * np.cos(th), 2 * np.sin(th)]))
    assert abs(kappa.mean() - 0.5) < 1e-4
    # friction ellipse: never faster than the independent rule, and grip use (ax/a_long)^2 + (ay/a_lat)^2 <= 1
    th = np.linspace(0, 2 * np.pi, 400, endpoint=False)
    r = 3 + 0.8 * np.sin(3 * th)
    seg, kappa, _ = geometry(np.column_stack([1.5 * r * np.cos(th), r * np.sin(th)]))
    for vm, al, aa, ab, sl in [(3.0, 1.5, 1.5, 0.89, 0.68), (3.0, 3.0, 1.5, 1.5, 0.0), (1.5, 1.5, 0.5, 1.0, 0.0)]:
        lim = Limits(vm, al, aa, ab, sl)
        v0, l0 = speed_profile(kappa, seg, lim)
        lim.gg = True
        v1, l1 = speed_profile(kappa, seg, lim)
        assert l1 >= l0 - 1e-9 and np.all(v1 <= v0 + 1e-9)
        assert grip_use(v1, kappa, seg, lim).max() <= 1.0 + 0.02, grip_use(v1, kappa, seg, lim).max()
    print('line.py selftest OK (speed profile == car PP rule on 15 cases; circle curvature; friction ellipse)')


if __name__ == '__main__':
    selftest()
