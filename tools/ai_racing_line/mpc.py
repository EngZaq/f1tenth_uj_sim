#!/usr/bin/env python3
"""Delay-aware MPC for the F1TENTH UJ car + a Gym-faithful offline plant to develop and check it. NumPy / SciPy.

Why: at 3 m/s every line failed with the car's Pure Pursuit (PP) once the measured 0.26 s actuation delay was in the
loop; the limit was the controller, not the line. PP steers at one look-ahead point and only reacts to errors it
already has. This controller plans the next 1.2 s of steering with a model of the car, knows which commands are
still "in the pipe" (the delay), and steers like a race car: at speed only as much as the grip can use.

1. GymCar: the F1TENTH Gym's own vehicle, checked line by line against the team's f1tenth_gym fork on Zaid's laptop
   (14 Dec): 'st' single-track model with linear tyres, f1tenth parameters, RK4 at 0.01 s, bang-bang steering servo
   3.2 rad/s, speed P-loop; plus the relay's delay and the shim's caps (left 0.349 / right 0.315 rad).
   validate() replays 15 measured Gym runs with our PP copy (10/15 statuses agree; PP sits on its 0.4 m stop rule,
   so small differences flip finished / DNF).
2. MPC: linear time-varying MPC on the dynamic single-track model in path coordinates
     z = [e, h, vy, r, d]: lateral error, heading error, lateral speed, yaw rate, actual steering angle
     e' = v h + vy,  h' = r - v kappa,  vy', r' from the axle forces (same linear tyres as the Gym),
     d' = (u(t - delay) - d) / tau
   exact discretisation per stage (matrix exponential), horizon 24 x 0.05 s; the first delay/dt inputs are the
   commands already sent (delay compensation by construction); cost q_e e^2 + q_h h^2 + r_du du^2 + r_u (u - u_ff)^2
   with u_ff the steady-state steering of the path (Ackermann + understeer); box |u| <= min(car caps, steering
   for a_y = ay_max at the predicted speed) = race-car steering; projected-gradient + Newton QP (24 variables).
   Speed: the line's speed profile at the point the car reaches when the command lands. Inputs: pose, speed,
   lateral speed and yaw rate (Gym odometry twist).
3. Safety, minimal (Zaid, 14 Dec): stop only if |e| > 0.6 m or |h| > 60 deg; max-speed lines keep 0.30 m from the
   walls (car half-width 0.155 m) instead of 0.45 m (formula_line.py --clear 0.30, scenario F_max_gym).

Results in this model (hall map, Gym car, 0.26 s delay + 0.04 s loop latency; 14 Dec):
  formula line C, 3 m/s:          MPC 9.90 s, XTE 0.07 m  | PP (best, Gym measured) 10.08 s, XTE 0.37 m
  F_max_gym line, top 6.6 m/s:    MPC 5.53 s, XTE 0.21 m, clearance >= 0.22 m, clean for delays 0.22-0.30 s
                                  PP on the same line: stops (XTE > 0.4 m)
  G_max_gym8, top 7.5 m/s:        MPC DNF (XTE 0.66 m): the delay is the limit there

  python3 mpc.py validate                      # GymCar + PP copy vs the measured Gym runs
  python3 mpc.py defects                       # the real car's defects (15 Dec tests) with / without compensation
  python3 mpc.py node --ros-args -p path_csv:=... [-p speed_csv:=...]    # ROS 2 node (see node())
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from line import Limits, geometry, speed_profile  # noqa: E402
from track import load_map  # noqa: E402

REPO = HERE.parents[1]
MAPS = dict(technical=REPO / 'maps/uj_technical_loop_v1.yaml',
            hall=REPO / 'reference/real_car/maps_20261210/map_clean.yaml')

# ---------------------------------------------------------------- plant: the Gym car ---------------------------------
GYM = dict(mu=1.0489, C_Sf=4.718, C_Sr=5.4562, lf=0.15875, lr=0.17145, h=0.074, m=3.74, I=0.04712, s_min=-0.4189,
           s_max=0.4189, sv_min=-3.2, sv_max=3.2, v_switch=7.319, a_max=9.51, v_min=-5.0, v_max=20.0,
           length=0.58, width=0.31)
SHIM = dict(left=0.349, right=0.315)          # car caps applied by car_contract_shim.py
G = 9.81


def _f_st(x, sv, acc, p):
    X, Y, D, V, PSI, R, B = x
    if V < 0.5:
        L = p['lf'] + p['lr']
        bh = math.atan(math.tan(D) * p['lr'] / L)
        bd = (1 / (1 + (math.tan(D) * p['lr'] / L) ** 2)) * (p['lr'] / (L * math.cos(D) ** 2)) * sv
        return np.array([V * math.cos(PSI + bh), V * math.sin(PSI + bh), sv, acc,
                         V * math.cos(bh) * math.tan(D) / L,
                         (1 / L) * (acc * math.cos(B) * math.tan(D) - V * math.sin(B) * math.tan(D) * bd
                                    + (V * math.cos(B) * sv) / (math.cos(D) ** 2)), bd])
    mu, cf, cr, lf, lr, h, m, I = (p[k] for k in ('mu', 'C_Sf', 'C_Sr', 'lf', 'lr', 'h', 'm', 'I'))
    glr = G * lr - acc * h
    glf = G * lf + acc * h
    rdd = (mu * m) / (I * (lf + lr)) * (lf * cf * glr * D + (lr * cr * glf - lf * cf * glr) * B
                                         - (lf * lf * cf * glr + lr * lr * cr * glf) * (R / V))
    bdt = (mu / (V * (lr + lf))) * (cf * glr * D - (cr * glf + cf * glr) * B + (cr * glf * lr - cf * glr * lf) * (R / V)) - R
    return np.array([V * math.cos(PSI + B), V * math.sin(PSI + B), sv, acc, R, rdd, bdt])


class GymCar:
    """f1tenth_gym 'st' model + its low-level loops, RK4, dt 0.01 (gym_bridge SimulationConfig)."""

    def __init__(self, x, y, yaw, p=GYM, dt=0.01):
        self.p, self.dt = p, dt
        self.s = np.array([x, y, 0.0, 0.0, yaw, 0.0, 0.0])

    def _controls(self, steer, speed):
        p = self.p
        D, V = self.s[2], self.s[3]
        diff = steer - D
        sv = math.copysign(p['sv_max'], diff) if abs(diff) > 1e-4 else 0.0
        if (D <= p['s_min'] and sv <= 0) or (D >= p['s_max'] and sv >= 0):
            sv = 0.0
        vd = speed - V
        if V > 0:
            acc = (10 * p['a_max'] / p['v_max']) * vd if vd > 0 else (10 * p['a_max'] / -p['v_min']) * vd
        else:
            acc = (2 * p['a_max'] / p['v_max']) * vd if vd > 0 else (2 * p['a_max'] / -p['v_min']) * vd
        uac = p['a_max'] if V <= p['v_switch'] else p['a_max'] * p['v_switch'] / V
        if (V <= p['v_min'] and acc <= 0) or (V >= p['v_max'] and acc >= 0):
            acc = 0.0
        acc = max(-p['a_max'], min(uac, acc))
        return sv, acc

    def step(self, steer, speed):
        steer = max(self.p['s_min'], min(self.p['s_max'], steer))
        sv, acc = self._controls(steer, speed)
        x, dt, p = self.s, self.dt, self.p
        k1 = _f_st(x, sv, acc, p)
        k2 = _f_st(x + 0.5 * dt * k1, sv, acc, p)
        k3 = _f_st(x + 0.5 * dt * k2, sv, acc, p)
        k4 = _f_st(x + dt * k3, sv, acc, p)
        self.s = x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        self.s[4] = (self.s[4] + math.pi) % (2 * math.pi) - math.pi

    @property
    def pose(self):
        return self.s[0], self.s[1], self.s[4]

    @property
    def v(self):
        return self.s[3]

    def corners(self):
        """Gym collision body: 0.58 x 0.31 m, centre wheelbase/2 ahead of the reference point."""
        x, y, th = self.pose
        c = (self.p['lf'] + self.p['lr']) / 2
        cx, cy = x + c * math.cos(th), y + c * math.sin(th)
        hl, hw = self.p['length'] / 2, self.p['width'] / 2
        pts = []
        for a, b in ((hl, hw), (hl, -hw), (-hl, hw), (-hl, -hw), (hl, 0), (0, hw), (0, -hw), (-hl, 0)):
            pts.append((cx + a * math.cos(th) - b * math.sin(th), cy + a * math.sin(th) + b * math.cos(th)))
        return np.array(pts)


# ---------------------------------------------------------------- the line ------------------------------------------
class Line:
    def __init__(self, csv, speed_csv=None):
        a = np.genfromtxt(csv, delimiter=',', names=True)
        self.x, self.y = np.asarray(a['x'], float), np.asarray(a['y'], float)
        self.yaw, self.kappa = np.asarray(a['yaw'], float), np.asarray(a['curvature'], float)
        self.n = len(self.x)
        self.seg = np.hypot(np.diff(np.append(self.x, self.x[0])), np.diff(np.append(self.y, self.y[0])))
        self.s = np.concatenate([[0], np.cumsum(self.seg[:-1])])
        self.L = float(self.seg.sum())
        self.v = None
        if speed_csv is not None:
            self.v = np.asarray(np.genfromtxt(speed_csv, delimiter=',', names=True)['planned_speed_mps'], float)

    def profile_pp(self, v_max, a_lat, a_accel, a_brake):
        self.v, lap = speed_profile(self.kappa, self.seg, Limits(v_max=v_max, a_lat=a_lat, a_accel=a_accel,
                                                                 a_brake=a_brake))
        return lap

    def nearest(self, x, y, i0=None, win=80):
        if i0 is None:
            return int(np.argmin((self.x - x) ** 2 + (self.y - y) ** 2))
        w = np.arange(i0 - 10, i0 + win) % self.n
        return int(w[np.argmin((self.x[w] - x) ** 2 + (self.y[w] - y) ** 2)])

    def errors(self, k, x, y, th):
        e = (x - self.x[k]) * -math.sin(self.yaw[k]) + (y - self.y[k]) * math.cos(self.yaw[k])
        h = (th - self.yaw[k] + math.pi) % (2 * math.pi) - math.pi
        return e, h


# ---------------------------------------------------------------- controllers ---------------------------------------
class PurePursuit:
    """Our copy of the car's pure_pursuit_driver law (Ld = clamp(0.3 + 0.5 v, 0.6, 1.6), steer_delay_s projection
    with the wheelbase PP believes in), for validating GymCar against the measured Gym runs."""
    name = 'pp'

    def __init__(self, line, wheelbase=0.26, comp=0.0, xte_stop=0.4, herr_stop=35.0):
        self.ln, self.L, self.comp, self.xs, self.hs = line, wheelbase, comp, xte_stop, herr_stop
        self.last = 0.0
        self.k = None

    def __call__(self, x, y, th, v):
        ln = self.ln
        self.k = ln.nearest(x, y, self.k)
        e, h = ln.errors(self.k, x, y, th)
        if abs(e) > self.xs or abs(math.degrees(h)) > self.hs:
            return None, e, h
        px, py, pth, kk = x, y, th, self.k
        if self.comp > 0 and v > 0:
            kap = math.tan(self.last) / self.L
            ds = v * self.comp
            if abs(kap) < 1e-6:
                px, py = x + ds * math.cos(th), y + ds * math.sin(th)
            else:
                pth = th + kap * ds
                px, py = x + (math.sin(pth) - math.sin(th)) / kap, y - (math.cos(pth) - math.cos(th)) / kap
            kk = ln.nearest(px, py, self.k)
        Ld = min(1.6, max(0.6, 0.3 + 0.5 * v))
        j, acc = kk, 0.0
        while acc < Ld:
            acc += ln.seg[j]
            j = (j + 1) % ln.n
        dx, dy = ln.x[j] - px, ln.y[j] - py
        c, s = math.cos(pth), math.sin(pth)
        lx, ly = c * dx + s * dy, -s * dx + c * dy
        d = math.atan2(2 * self.L * math.sin(math.atan2(ly, lx)), math.hypot(lx, ly))
        d = max(-SHIM['right'], min(SHIM['left'], d))
        self.last = d
        return (d, float(ln.v[self.k])), e, h


class MPC:
    """Delay-aware LTV-MPC on the dynamic single-track model in path coordinates (see module doc).

    state z = [e, h, vy, r, d]  (lateral error, heading error, lateral speed, yaw rate, actual steering angle)
      e' = v h + vy          h' = r - v kappa
      vy' = (Fyf + Fyr)/m - v r      r' = (lf Fyf - lr Fyr)/I        d' = (u(t - delay) - d)/tau
      Fyf = Cf (d - (vy + lf r)/v),  Fyr = Cr ((lr r - vy)/v)     (linear axle stiffness, as in the Gym 'st' model)
    Exact zero-order-hold discretisation per stage (matrix exponential), so it stays right from 1 to 8 m/s."""
    name = 'mpc'

    def __init__(self, line, delay=0.25, dt=0.05, N=24, p=GYM, tau=0.04, q_e=5.0, q_h=5.0, q_r=0.0,
                 r_du=10.0, r_u=0.5, q_eN=100.0, steer_left=SHIM['left'], steer_right=SHIM['right'],
                 xte_stop=0.6, herr_stop=60.0, rate_max=3.2, ay_max=10.0, bias_tau=2.0, bias_max=0.08,
                 max_age=0.6):
        from scipy.linalg import expm
        self._expm = expm
        self.ln = line
        self.dt, self.N, self.tau = dt, N, tau
        self.D = int(round(delay / dt))
        self.lead = delay
        L = p['lf'] + p['lr']
        self.m, self.I, self.lf, self.lr, self.Lwb = p['m'], p['I'], p['lf'], p['lr'], L
        # axle cornering stiffness [N/rad] exactly as the Gym model forms them (mu m C_S g l / L)
        self.Cf = p['mu'] * p['m'] * p['C_Sf'] * G * p['lr'] / L
        self.Cr = p['mu'] * p['m'] * p['C_Sr'] * G * p['lf'] / L
        self.Kv = p['m'] / L * (p['lr'] / self.Cf - p['lf'] / self.Cr)     # understeer gradient [rad/(m/s^2)]
        self.q = (q_e, q_h, q_r, r_du, r_u, q_eN)
        self.lo, self.hi = -steer_right, steer_left
        self.xs, self.hs = xte_stop, herr_stop
        self.rate = rate_max
        self.ay_max = ay_max
        self.sent = [0.0] * self.D
        self.d_est = 0.0
        # real-car defects handled in software (15 Dec car tests):
        #  - steering offset (car drifts 17-21 cm on straights): estimated online from the yaw rate (offset-free MPC)
        #  - pose that arrives late or in bursts (EKF input dropping to 4 Hz): predicted forward with the model
        self.bias, self.bias_tau, self.bias_max = 0.0, bias_tau, bias_max
        self.max_m = int(round(max_age / dt))
        self.hist = [0.0] * (self.D + self.max_m)          # every command sent, oldest first
        self.d_hist = [0.0] * (self.max_m + 1)             # servo-angle estimate at each call
        self.k = None
        self.u_prev = np.zeros(N)
        self._cache = {}

    def _index_ahead(self, k, dist):
        ln = self.ln
        j, acc = k, 0.0
        while acc < dist:
            acc += ln.seg[j]
            j = (j + 1) % ln.n
        return j

    def _disc(self, v):
        """(Ad, Bd, Ed) for speed v (cached on a 0.05 m/s grid): z+ = Ad z + Bd u + Ed kappa."""
        key = round(max(v, 0.8) * 20)
        if key in self._cache:
            return self._cache[key]
        v = key / 20.0
        m, I, lf, lr, Cf, Cr, tau = self.m, self.I, self.lf, self.lr, self.Cf, self.Cr, self.tau
        A = np.zeros((5, 5))
        A[0, 1], A[0, 2] = v, 1.0
        A[1, 3] = 1.0
        A[2, 2], A[2, 3], A[2, 4] = -(Cf + Cr) / (m * v), (lr * Cr - lf * Cf) / (m * v) - v, Cf / m
        A[3, 2], A[3, 3], A[3, 4] = (lr * Cr - lf * Cf) / (I * v), -(lf * lf * Cf + lr * lr * Cr) / (I * v), lf * Cf / I
        A[4, 4] = -1.0 / tau
        M = np.zeros((7, 7))
        M[:5, :5] = A
        M[4, 5] = 1.0 / tau            # input u
        M[1, 6] = -v                   # kappa (held over the stage)
        Phi = self._expm(M * self.dt)
        out = (Phi[:5, :5], Phi[:5, 5], Phi[:5, 6])
        self._cache[key] = out
        return out

    def __call__(self, x, y, th, v, vy=None, r=None, age=0.0):
        """age: how old the pose / speed measurement is [s] (0 = taken now). Up to max_age it is predicted forward."""
        ln, dt, N, D = self.ln, self.dt, self.N, self.D
        m = min(self.max_m, max(0, int(round(age / dt))))
        self.k = ln.nearest(x, y, self.k)
        e, h = ln.errors(self.k, x, y, th)
        if abs(e) > self.xs or abs(math.degrees(h)) > self.hs:
            return None, e, h
        d_meas = self.d_hist[-1 - m]                    # servo angle when the measurement was taken
        if r is None:                           # no yaw-rate measurement: steady-state guess from the steering
            r = v * math.tan(d_meas + self.bias) / self.Lwb
        elif m == 0 and v > 1.0 and abs(r) < 6.0:
            # steering offset: the wheel angle the measured yaw rate needs, minus the angle we believe we set
            need = math.atan(self.Lwb * r / v) + self.Kv * v * r
            a = 1 - math.exp(-dt / self.bias_tau)
            self.bias = max(-self.bias_max, min(self.bias_max, self.bias + a * (need - d_meas - self.bias)))
        if vy is None:
            vy = 0.0
        b = self.bias
        # speed and curvature the car will see from the measurement, through the delay and the horizon
        P = D + m
        vs, ks = np.empty(N + P), np.empty(N + P)
        idx, vcur = self.k, max(v, 0.3)
        for i in range(N + P):
            vp = max(0.3, 0.5 * (vcur + float(ln.v[idx])))
            vs[i], ks[i] = vp, ln.kappa[idx]
            idx = self._index_ahead(idx, vp * dt)
            vcur = vp
        # roll forward the commands already sent (fixed): the ones in the delay pipe + those since the measurement
        z = np.array([e, h, vy, r, d_meas])
        past = self.hist[len(self.hist) - P:] if P else []
        for i in range(P):
            Ad, Bd, Ed = self._disc(vs[i])
            z = Ad @ z + Bd * (past[i] + b) + Ed * ks[i]
        vs, ks = vs[m:], ks[m:]
        # condensed prediction over the N free inputs
        n = 5
        Sx = np.zeros((N * n, n))
        Su = np.zeros((N * n, N))
        Sc = np.zeros(N * n)
        Pk, ck = np.eye(n), np.zeros(n)
        Bs = []
        for i in range(N):
            Ad, Bd, Ed = self._disc(vs[D + i])
            Pk = Ad @ Pk
            ck = Ad @ ck + Ed * ks[D + i]
            Sx[i * n:(i + 1) * n] = Pk
            Sc[i * n:(i + 1) * n] = ck
            if i > 0:
                Su[i * n:(i + 1) * n, :i] = Ad @ Su[(i - 1) * n:i * n, :i]
            Su[i * n:(i + 1) * n, i] = Bd
        q_e, q_h, q_r, r_du, r_u, q_eN = self.q
        Sc = Sc + Su @ np.full(N, b)                    # the offset acts on every future command
        Qd = np.tile([q_e, q_h, 0.0, q_r, 0.0], N)
        Qd[-5], Qd[-4] = q_eN, 5 * q_h
        # steady-state steering for the path (Ackermann + understeer) as the input reference
        vh, kh = vs[D:], ks[D:]
        ff = np.clip(np.arctan(self.Lwb * kh) + self.Kv * vh * vh * kh - b, self.lo, self.hi)
        Dm = np.eye(N) - np.eye(N, k=-1)
        u_last = self.sent[-1] if D > 0 else self.d_est
        d0 = np.zeros(N)
        d0[0] = u_last
        H = Su.T @ (Qd[:, None] * Su) + r_du * Dm.T @ Dm + r_u * np.eye(N)
        g = Su.T @ (Qd * (Sx @ z + Sc)) - r_du * Dm.T @ d0 - r_u * ff
        # race-car steering: at speed only the steering the grip can use (a_y <= ay_max), full lock only when slow
        dl = np.arctan(self.Lwb * self.ay_max / np.maximum(vh, 0.3) ** 2) + self.Kv * self.ay_max
        lo, hi = np.maximum(self.lo, -dl), np.minimum(self.hi, dl)
        lo, hi = np.minimum(lo, ff), np.maximum(hi, ff)
        U = self._qp_box(H, g, np.clip(np.append(self.u_prev[1:], self.u_prev[-1]), lo, hi), lo, hi)
        self.u_prev = U
        u0 = float(U[0])
        u0 = max(u_last - self.rate * dt, min(u_last + self.rate * dt, u0))
        if D > 0:
            arriving = self.sent.pop(0)
            self.sent.append(u0)
        else:
            arriving = u0
        self.hist = self.hist[1:] + [u0]
        self.d_est += (1 - math.exp(-dt / self.tau)) * (arriving - self.d_est)
        self.d_hist = self.d_hist[1:] + [self.d_est]
        j = self._index_ahead(self.k, max(v, 0.3) * self.lead)
        return (u0, float(ln.v[j])), e, h

    def _qp_box(self, H, g, u0, lo, hi, iters=80):
        """min 1/2 u'Hu + g'u, lo <= u <= hi: projected gradient, then a Newton polish on the free set."""
        u = u0.copy()
        L = np.linalg.eigvalsh(H)[-1]
        for _ in range(iters):
            un = np.clip(u - (H @ u + g) / L, lo, hi)
            if np.max(np.abs(un - u)) < 1e-6:
                u = un
                break
            u = un
        for _ in range(3):
            free = (u > lo + 1e-6) & (u < hi - 1e-6)
            if not free.any():
                break
            Hf = H[np.ix_(free, free)]
            rhs = -(g[free] + H[np.ix_(free, ~free)] @ u[~free])
            try:
                cand = u.copy()
                cand[free] = np.clip(np.linalg.solve(Hf, rhs), lo[free], hi[free])
            except np.linalg.LinAlgError:
                break
            if 0.5 * cand @ H @ cand + g @ cand <= 0.5 * u @ H @ u + g @ u + 1e-12:
                u = cand
            else:
                break
        return u


# ---------------------------------------------------------------- closed loop ---------------------------------------
def run(line, ctrl, gm, laps=3, delay=0.26, dt_ctrl=0.05, max_speed=20.0, t_max=None, stop_hold=0.2, meas_rate=True):
    """Controller at 1/dt_ctrl Hz -> relay (delay) -> shim caps / zero when stale -> GymCar.
    Returns lap times, XTE, clearance (Gym body), collisions, stop."""
    car = GymCar(line.x[0], line.y[0], line.yaw[0])
    nd = int(round(delay / car.dt))
    q = [(0.0, 0.0)] * nd
    cmd = (0.0, 0.0)
    last_cmd_t = 0.0
    t, k_prev, lap_t, t_lap0 = 0.0, 0, [], None
    xte = []
    clr_min, coll, stopped = 9.0, 0, False
    in_coll = False
    steps_ctrl = int(round(dt_ctrl / car.dt))
    t_max = t_max or (laps * line.L / 0.5 + 20)
    i = 0
    k_lap = None
    while len(lap_t) < laps and t < t_max:
        if i % steps_ctrl == 0:
            x, y, th = car.pose
            if getattr(ctrl, 'name', '') == 'mpc' and meas_rate:
                out, e, h = ctrl(x, y, th, car.v, vy=car.v * math.sin(car.s[6]), r=car.s[5])
            else:
                out, e, h = ctrl(x, y, th, car.v)
            xte.append(e)
            if out is None:
                stopped = True
            else:
                cmd = (out[1], out[0])
                last_cmd_t = t
            k_lap = line.nearest(x, y, k_lap)
            if k_lap < k_prev and k_prev - k_lap > line.n / 2:
                if t_lap0 is not None:
                    lap_t.append(t - t_lap0)
                t_lap0 = t
            if t_lap0 is None and car.v > 0.05:
                t_lap0 = t
            k_prev = k_lap
        fresh = (t - last_cmd_t) < stop_hold and not stopped
        sp, st = cmd if fresh else (0.0, 0.0)
        sp = max(0.0, min(max_speed, sp))
        st = max(-SHIM['right'], min(SHIM['left'], st))
        q.append((sp, st))
        sp_d, st_d = q.pop(0)
        car.step(st_d, sp_d)
        t += car.dt
        i += 1
        if i % 5 == 0:
            c = gm.clear(car.corners()[:, 0], car.corners()[:, 1])
            cm = float(c.min())
            clr_min = min(clr_min, cm)
            hit = cm < gm.res * 0.6
            if hit and not in_coll:
                coll += 1
            in_coll = hit
        if stopped and car.v < 0.05:
            break
    xa = np.abs(np.array(xte)) if xte else np.zeros(1)
    fly = lap_t[1:] if len(lap_t) > 1 else []
    return dict(laps=len(lap_t), lap_times=[round(v, 3) for v in lap_t],
                flying=round(float(np.mean(fly)), 3) if fly else None, xte_max=round(float(xa.max()), 3),
                xte_rms=round(float(np.sqrt(np.mean(xa ** 2))), 3), clearance_min=round(clr_min, 3),
                collisions=coll, stopped=stopped, v_max=None)


# ---------------------------------------------------------------- real-car defects (15 Dec car tests) -------------
def run_defects(line, ctrl, gm, laps=4, delay=0.26, bias=0.0, backlash=0.0, pose_hz=None, drop=None, dt_ctrl=0.05,
                max_speed=9):
    """Closed loop with the real car's defects put into the Gym car: actuation delay, steering offset [rad] (drift on
    straights), linkage play / backlash [rad], pose at pose_hz, pose dropouts drop=(start, length, period) [s]
    (EKF input dying). XTE is measured on the TRUE pose."""
    car = GymCar(line.x[0], line.y[0], line.yaw[0]); nd=int(round(delay/car.dt)); q=[(0.0,0.0)]*nd
    cmd=(0.0,0.0); last=0.0; t=0; kp=0; lap=[]; t0=None; xte=[]; clr=9; coll=0; stopped=False; inc=False; kl=None
    meas=None; t_meas=-1; act=0.0; i=0; tmax=laps*line.L/0.5+20
    while len(lap)<laps and t<tmax:
        if pose_hz is None or t - t_meas >= 1.0/pose_hz - 1e-9:
            if not (drop and drop[0] <= t % drop[2] < drop[0]+drop[1]):
                meas=(car.pose, car.v, car.v*math.sin(car.s[6]), car.s[5], t); t_meas=t
        if i%5==0:
            (x,y,th),v,vy,r,tm = meas
            if hasattr(ctrl,'age'): ctrl.age = t-tm
            out,e,h = ctrl(x,y,th,v,vy=vy,r=r,age=t-tm) if getattr(ctrl,'name','')=='mpc' else ctrl(x,y,th,v)
            xt,_ = line.errors(line.nearest(*car.pose[:2]), *car.pose); xte.append(xt)
            if out is None: stopped=True
            else: cmd=(out[1],out[0]); last=t
            kl=line.nearest(car.pose[0],car.pose[1],kl)
            if kl<kp and kp-kl>line.n/2:
                if t0 is not None: lap.append(t-t0)
                t0=t
            if t0 is None and car.v>0.05: t0=t
            kp=kl
        fresh=(t-last)<0.2 and not stopped
        sp,st = cmd if fresh else (0.0,0.0)
        sp=max(0,min(max_speed,sp)); st=max(-SHIM['right'],min(SHIM['left'],st))
        q.append((sp,st)); spd,std=q.pop(0)
        # backlash: wheel angle follows the servo only after the play is taken up
        if std > act + backlash: act = std - backlash
        elif std < act - backlash: act = std + backlash
        car.step(act + bias, spd); t+=car.dt; i+=1
        if i%5==0:
            c=float(gm.clear(car.corners()[:,0],car.corners()[:,1]).min()); clr=min(clr,c); hit=c<gm.res*0.6
            if hit and not inc: coll+=1
            inc=hit
        if stopped and car.v<0.05: break
    xa=np.abs(np.array(xte)); fly=lap[1:]
    return dict(ok=len(lap)>=laps and not stopped and coll==0, laps=len(lap), fly=round(float(np.mean(fly)),2) if fly else None,
                xmax=round(float(xa.max()),3), xmean=round(float(np.mean(xa[len(xa)//3:])),3), clr=round(clr,3), coll=coll)


DEFECT_CASES = [('nominal, delay 0.26 s', {}), ('delay 0.23 s', dict(delay=0.23)), ('delay 0.36 s', dict(delay=0.36)),
                ('steering offset +0.03 rad', dict(bias=0.03)), ('linkage play 0.02 rad', dict(backlash=0.02)),
                ('pose at 4 Hz', dict(pose_hz=4)), ('pose lost 0.5 s every 5 s', dict(drop=(1.0, 0.5, 5.0))),
                ('all: 0.36 s, offset, play, 10 Hz', dict(delay=0.36, bias=0.03, backlash=0.02, pose_hz=10))]


def defects():
    """The hall 3 m/s line with each car defect, MPC with and without its compensation (offset estimate, pose
    prediction) switched off. Prints a table."""
    gm = load_map(str(MAPS['hall']))

    def line():
        ln = Line(HERE / 'results_formula/ga_formula_line_C_3mps_lat1p5.csv')
        ln.profile_pp(3.0, 3.0, 2.0, 2.0)
        return ln

    print('%-34s %-30s %-30s' % ('defect', 'MPC, compensation off', 'MPC, compensation on'))
    for name, kw in DEFECT_CASES:
        cols = []
        for comp in (False, True):
            ln = line()
            c = MPC(ln, bias_max=0.08 if comp else 0.0, max_age=0.6 if comp else 0.0)
            r = run_defects(ln, c, gm, **kw)
            cols.append('%s lap %.2f s, XTE max %.2f / mean %.3f m' % ('ok ' if r['ok'] else 'DNF', r['fly'] or 0,
                                                                   r['xmax'], r['xmean']))
        print('%-34s %-30s | %s' % (name, cols[0], cols[1]), flush=True)


# ---------------------------------------------------------------- validation against measured Gym runs --------------
GYM_RUNS = [   # (name, track, line csv, speed csv or None, PP v_max/a_lat/accel/brake, PP wheelbase, comp, delay, measured)
    ('G2-B-ga-nodelay', 'technical', 'results_gym_technical/ga_line_B_cap_1p5.csv', None, (1.5, 1.5, 0.5, 1.0), 0.26, 0, 0,
     dict(status='finished', flying=22.325, xte=0.080)),
    ('G2-B-ga-delay', 'technical', 'results_gym_technical/ga_line_B_cap_1p5.csv', None, (1.5, 1.5, 0.5, 1.0), 0.26, 0, 0.26,
     dict(status='finished', flying=22.525, xte=0.068)),
    ('G2-C-ga-nodelay', 'technical', 'results_gym_technical/ga_line_C_3mps_lat1p5.csv', None, (3, 1.5, 1.5, 1.5), 0.26, 0, 0,
     dict(status='finished', flying=15.517, xte=0.156)),
    ('G2-C-tum-nodelay', 'technical', 'results_gym_technical/tum_mincurv_line_C_3mps_lat1p5.csv', None, (3, 1.5, 1.5, 1.5), 0.26, 0, 0,
     dict(status='finished', flying=15.542, xte=0.160)),
    ('G2-C-ga-delay', 'technical', 'results_gym_technical/ga_line_C_3mps_lat1p5.csv', None, (3, 1.5, 1.5, 1.5), 0.26, 0, 0.26,
     dict(status='dnf', xte=0.531)),
    ('G2-C-tum-delay', 'technical', 'results_gym_technical/tum_mincurv_line_C_3mps_lat1p5.csv', None, (3, 1.5, 1.5, 1.5), 0.26, 0, 0.26,
     dict(status='finished', flying=16.149, xte=0.412)),
    ('G2-C-ga-comp (PP wb 0.26)', 'technical', 'results_gym_technical/ga_line_C_3mps_lat1p5.csv', None, (3, 1.5, 1.5, 1.5), 0.26, 0.25, 0.26,
     dict(status='dnf', xte=0.402)),
    ('G4-C-ga-comp-wb33', 'technical', 'results_gym_technical/ga_line_C_3mps_lat1p5.csv', None, (3, 1.5, 1.5, 1.5), 0.33, 0.25, 0.26,
     dict(status='finished', flying=15.533, xte=0.218)),
    ('G4-C-tum-comp-wb33', 'technical', 'results_gym_technical/tum_mincurv_line_C_3mps_lat1p5.csv', None, (3, 1.5, 1.5, 1.5), 0.33, 0.25, 0.26,
     dict(status='dnf', xte=0.498)),
    ('H-B-ga-delay', 'hall', 'results/ga_line_B_cap_1p5.csv', None, (1.5, 1.5, 0.5, 1.0), 0.26, 0, 0.26,
     dict(status='finished', flying=14.433, xte=0.081)),
    ('H-B-tum-delay', 'hall', 'results/tum_mincurv_line_B_cap_1p5.csv', None, (1.5, 1.5, 0.5, 1.0), 0.26, 0, 0.26,
     dict(status='finished', flying=14.817, xte=0.058)),
    ('F-C-tum-delay', 'hall', 'results_formula/tum_line_C_3mps_lat1p5.csv', None, (3, 1.5, 1.5, 1.5), 0.26, 0, 0.26,
     dict(status='finished', flying=10.592, xte=0.352)),
    ('F-C-formula-line-delay', 'hall', 'results_formula/ga_formula_line_C_3mps_lat1p5.csv', None, (3, 1.5, 1.5, 1.5), 0.26, 0, 0.26,
     dict(status='dnf', xte=0.438)),
    ('F-C-formula-line-comp-wb33', 'hall', 'results_formula/ga_formula_line_C_3mps_lat1p5.csv', None, (3, 1.5, 1.5, 1.5), 0.33, 0.25, 0.26,
     dict(status='finished', flying=10.083, xte=0.373)),
    ('F-D-formula-line-comp-wb33', 'hall', 'results_formula/ga_formula_line_D_3mps_lat3.csv', None, (3, 3.0, 1.5, 1.5), 0.33, 0.25, 0.26,
     dict(status='dnf', xte=0.946)),
]


def validate(laps=3):
    rows = []
    gms = {k: load_map(str(v)) for k, v in MAPS.items()}
    for name, tr, csv, spd, pp, wb, comp, delay, meas in GYM_RUNS:
        ln = Line(HERE / csv, None if spd is None else HERE / spd)
        if ln.v is None:
            ln.profile_pp(*pp)
        r = run(ln, PurePursuit(ln, wheelbase=wb, comp=comp), gms[tr], laps=laps, delay=delay, max_speed=pp[0])
        st = 'finished' if r['laps'] >= laps and not r['stopped'] and r['collisions'] == 0 else 'dnf'
        rows.append(dict(run=name, model_status=st, gym_status=meas['status'], model_flying=r['flying'],
                         gym_flying=meas.get('flying'), model_xte=r['xte_max'], gym_xte=meas['xte'],
                         model_clr=r['clearance_min'], model_coll=r['collisions']))
        print(f"{name:28s} model {st:8s} {str(r['flying']):>7s} s xte {r['xte_max']:.3f} coll {r['collisions']}"
              f" | Gym {meas['status']:8s} {str(meas.get('flying', '')):>7s} s xte {meas['xte']:.3f}", flush=True)
    agree = sum(r['model_status'] == r['gym_status'] for r in rows)
    print(f'status agreement {agree}/{len(rows)}')
    return rows


def node(argv):
    """ROS 2 node with Pure Pursuit's I/O (SIMULATION: the Gym; the real car needs its own model numbers first).
    Pose: TF map_frame -> base_frame. Speed, lateral speed, yaw rate: odom twist. Publishes AckermannDriveStamped on
    /exploration/drive at rate_hz, only while /control/status says AUTO_ACTIVE (as PP), and stops publishing on
    |e| > max_xte_m, |heading error| > max_heading_err_deg, pose older than max_pose_age_s or odom older than 0.3 s.

      python3 mpc.py node --ros-args -p path_csv:=LINE.csv [-p speed_csv:=LINE_speed.csv | -p v_max_mps:=6.0
          -p a_lat_mps2:=6.0 -p a_accel_mps2:=5.0 -p a_brake_mps2:=5.0] -p delay_s:=0.25 -p map_frame:=car_map
          -p base_frame:=ego_racecar/base_link -p odom_topic:=/ego_racecar/odom"""
    import rclpy
    from ackermann_msgs.msg import AckermannDriveStamped
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.time import Time
    from std_msgs.msg import Float32, String
    from tf2_ros import Buffer, TransformException, TransformListener

    defaults = dict(path_csv='', speed_csv='', v_max_mps=6.0, a_lat_mps2=6.0, a_accel_mps2=5.0, a_brake_mps2=5.0,
                    speed_cap_mps=8.0, delay_s=0.25, rate_hz=20.0, horizon_s=1.2, map_frame='car_map',
                    base_frame='ego_racecar/base_link', odom_topic='/ego_racecar/odom',
                    max_xte_m=0.6, max_heading_err_deg=60.0, max_pose_age_s=0.6, odom_ttl_s=0.6,
                    max_steer_left_rad=SHIM['left'], max_steer_right_rad=SHIM['right'], status_ttl_s=0.5)

    class MPCNode(Node):
        def __init__(self):
            super().__init__('mpc_driver')
            self.p = {}
            for k, v in defaults.items():
                self.declare_parameter(k, v)
                self.p[k] = self.get_parameter(k).value
            p = self.p
            if not p['path_csv']:
                raise SystemExit('mpc.py node: -p path_csv:=<line CSV> is required')
            ln = Line(p['path_csv'], p['speed_csv'] or None)
            if ln.v is None:
                lap = ln.profile_pp(p['v_max_mps'], p['a_lat_mps2'], p['a_accel_mps2'], p['a_brake_mps2'])
            else:
                lap = float(np.sum(ln.seg / np.maximum(ln.v, 0.1)))
            ln.v = np.minimum(ln.v, p['speed_cap_mps'])
            dt = 1.0 / p['rate_hz']
            self.mpc = MPC(ln, delay=p['delay_s'], dt=dt, N=int(round(p['horizon_s'] / dt)),
                           steer_left=p['max_steer_left_rad'], steer_right=p['max_steer_right_rad'],
                           xte_stop=p['max_xte_m'], herr_stop=p['max_heading_err_deg'],
                           max_age=p['max_pose_age_s'])
            self.tfb = Buffer()
            self.tfl = TransformListener(self.tfb, self)
            self.odom, self.odom_at, self.mux, self.mux_at = None, None, None, None
            self.reason = None
            self.pub = self.create_publisher(AckermannDriveStamped, '/exploration/drive', 10)
            self.st_pub = self.create_publisher(String, '/mpc/status', 10)
            self.xte_pub = self.create_publisher(Float32, '/mpc/xte', 10)
            self.bias_pub = self.create_publisher(Float32, '/mpc/steer_offset', 10)
            self.create_subscription(Odometry, p['odom_topic'], self.on_odom, 20)
            self.create_subscription(String, '/control/status', self.on_status, 10)
            self.create_timer(dt, self.tick)
            self.get_logger().warn(
                'SIMULATION mpc_driver -> /exploration/drive at %.0f Hz: line %s (%.2f m, planned lap %.2f s, top '
                'speed %.2f m/s), delay %.2f s, horizon %.1f s, steering left %.3f / right %.3f rad, stops on |e| > '
                '%.2f m or heading > %.0f deg' % (p['rate_hz'], p['path_csv'], ln.L, lap, float(ln.v.max()),
                                                   p['delay_s'], p['horizon_s'], p['max_steer_left_rad'],
                                                   p['max_steer_right_rad'], p['max_xte_m'], p['max_heading_err_deg']))

        def on_odom(self, msg):
            t = msg.twist.twist
            self.odom, self.odom_at = (t.linear.x, t.linear.y, t.angular.z), time.monotonic()

        def on_status(self, msg):
            try:
                self.mux = json.loads(msg.data).get('mode')
            except (ValueError, AttributeError):
                return
            self.mux_at = time.monotonic()

        def status(self, reason):
            if reason != self.reason:
                self.get_logger().warn('state: %s' % reason)
                self.reason = reason
            self.st_pub.publish(String(data=reason))
            if reason == 'DRIVING':
                self.bias_pub.publish(Float32(data=float(self.mpc.bias)))

        def tick(self):
            p, mono = self.p, time.monotonic()
            if self.mux != 'AUTO_ACTIVE' or self.mux_at is None or mono - self.mux_at > p['status_ttl_s']:
                return self.status('WAIT_AUTO')
            if self.odom is None or mono - self.odom_at > p['odom_ttl_s']:
                return self.status('ODOM_STALE')
            try:
                tf = self.tfb.lookup_transform(p['map_frame'], p['base_frame'], Time())
            except TransformException:
                return self.status('NO_POSE')
            age = self.get_clock().now().nanoseconds * 1e-9 - (tf.header.stamp.sec + 1e-9 * tf.header.stamp.nanosec)
            if age > p['max_pose_age_s']:
                return self.status('POSE_STALE')
            q = tf.transform.rotation
            th = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
            vx, vy, r = self.odom
            out, e, h = self.mpc(tf.transform.translation.x, tf.transform.translation.y, th, math.hypot(vx, vy),
                                 vy=vy, r=r, age=max(0.0, age))
            self.xte_pub.publish(Float32(data=float(e)))
            if out is None:
                return self.status('XTE_TOO_LARGE' if abs(e) > p['max_xte_m'] else 'HEADING_ERROR_TOO_LARGE')
            msg = AckermannDriveStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'base_link'
            msg.drive.steering_angle, msg.drive.speed = float(out[0]), float(out[1])
            self.pub.publish(msg)
            self.status('DRIVING')

    rclpy.init(args=argv)
    n = MPCNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    if len(sys.argv) > 1 and sys.argv[1] == 'node':
        return node(sys.argv[2:])
    ap = argparse.ArgumentParser()
    ap.add_argument('cmd', choices=['validate', 'defects'])
    ap.add_argument('--laps', type=int, default=3)
    a = ap.parse_args()
    if a.cmd == 'validate':
        validate(a.laps)
    elif a.cmd == 'defects':
        defects()


if __name__ == '__main__':
    main()
