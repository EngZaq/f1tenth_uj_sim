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
  python3 mpc.py car [--track technical]       # the UJ car model (CarSim, mpc_core.CAR): PP vs MPC, 1.5-3.0 m/s
  python3 mpc.py delay [--track technical]     # assumed vs true steering delay -> max XTE (the setting that matters)
  python3 mpc.py technical --car-repo ~/f1tenth_uj_car   # the car's own driver code on the hard map: T-* predictions
The controller itself lives in mpc_core.py (NumPy only); the car repo vendors it into pure_pursuit_driver.py
(-p controller:=mpc / mpc_shadow, 16 Dec).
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
from mpc_core import CAR, CAR_DELAY_S, CAR_STEER, CAR_TUNING, GYM, MPC, Path as LinePath  # noqa: E402,F401

REPO = HERE.parents[1]
MAPS = dict(technical=REPO / 'maps/uj_technical_loop_v1.yaml',
            hall=REPO / 'reference/real_car/maps_20261210/map_clean.yaml')

# ---------------------------------------------------------------- plant: the Gym car ---------------------------------
GYM_FULL = dict(mu=1.0489, C_Sf=4.718, C_Sr=5.4562, lf=0.15875, lr=0.17145, h=0.074, m=3.74, I=0.04712, s_min=-0.4189,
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

    def __init__(self, x, y, yaw, p=GYM_FULL, dt=0.01):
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
class Line(LinePath):
    def __init__(self, csv, speed_csv=None):
        a = np.genfromtxt(csv, delimiter=',', names=True)
        v = None
        if speed_csv is not None:
            v = np.asarray(np.genfromtxt(speed_csv, delimiter=',', names=True)['planned_speed_mps'], float)
        super().__init__(a['x'], a['y'], a['yaw'], a['curvature'], v)

    def profile_pp(self, v_max, a_lat, a_accel, a_brake):
        self.v, lap = speed_profile(self.kappa, self.seg, Limits(v_max=v_max, a_lat=a_lat, a_accel=a_accel,
                                                                 a_brake=a_brake))
        return lap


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


# ---------------------------------------------------------------- the UJ car (not the Gym) -------------------------
class CarSim:
    """The UJ car as far as it is measured (vehicle_params.yaml + the 13 Dec bags), for car-readiness checks.
    Dynamic single-track with tyres that SATURATE at mu_real x load (the Gym's never do), base_link = rear axle,
    body 0.345 x 0.197 m from x = -0.040 to +0.305. Steering chain: command -> dead time (queue outside) -> servo lag
    tau -> linkage play +/-play -> gain x command + offset = wheel angle. Speed: first-order to the command, limited
    to a_acc / a_brake (12 Dec brake fits: about 2.5 m/s^2 from 2.55 m/s)."""

    def __init__(self, x, y, yaw, p=CAR, tau=0.11, play=0.0, gain=1.0, offset=0.0, mu_real=0.6, a_acc=2.0,
                 a_brake=2.5, dt=0.005):
        self.p, self.dt = p, dt
        self.tau, self.play, self.gain, self.offset, self.mu = tau, play, gain, offset, mu_real
        self.a_acc, self.a_brake = a_acc, a_brake
        L = p['lf'] + p['lr']
        self.Cf = p['mu'] * p['m'] * p['C_Sf'] * G * p['lr'] / L
        self.Cr = p['mu'] * p['m'] * p['C_Sr'] * G * p['lf'] / L
        self.Fzf, self.Fzr = p['m'] * G * p['lr'] / L, p['m'] * G * p['lf'] / L
        # state: rear-axle pose, body speeds at the CG, servo, wheel
        self.X, self.Y, self.psi, self.vx, self.vy, self.r = x, y, yaw, 0.0, 0.0, 0.0
        self.servo, self.wheel_in = 0.0, 0.0

    def step(self, steer_cmd, speed_cmd):
        p, dt = self.p, self.dt
        self.servo += (1 - math.exp(-dt / self.tau)) * (steer_cmd - self.servo)
        if self.servo > self.wheel_in + self.play:
            self.wheel_in = self.servo - self.play
        elif self.servo < self.wheel_in - self.play:
            self.wheel_in = self.servo + self.play
        d = self.gain * self.wheel_in + self.offset
        dv = speed_cmd - self.vx
        acc = max(-self.a_brake, min(self.a_acc, 4.0 * dv))
        lf, lr, m, I = p['lf'], p['lr'], p['m'], p['I']
        vx = max(self.vx, 0.05)
        if self.vx < 0.3:                          # kinematic at walking speed (slip angles undefined)
            self.vy, self.r = lr * math.tan(d) * self.vx / (lf + lr), self.vx * math.tan(d) / (lf + lr)
            dvy = dr = 0.0
        else:
            af = d - math.atan2(self.vy + lf * self.r, vx)
            ar = -math.atan2(self.vy - lr * self.r, vx)
            Ff = max(-self.mu * self.Fzf, min(self.mu * self.Fzf, self.Cf * af))
            Fr = max(-self.mu * self.Fzr, min(self.mu * self.Fzr, self.Cr * ar))
            dvy = (Ff * math.cos(d) + Fr) / m - vx * self.r
            dr = (lf * Ff * math.cos(d) - lr * Fr) / I
        self.vx = max(0.0, self.vx + acc * dt)
        self.vy += dvy * dt
        self.r += dr * dt
        # rear-axle velocity in the body frame = (vx, vy - lr r)
        ux, uy = self.vx, self.vy - lr * self.r
        c, s = math.cos(self.psi), math.sin(self.psi)
        self.X += (c * ux - s * uy) * dt
        self.Y += (s * ux + c * uy) * dt
        self.psi = (self.psi + self.r * dt + math.pi) % (2 * math.pi) - math.pi

    @property
    def pose(self):
        return self.X, self.Y, self.psi

    @property
    def v(self):
        return self.vx

    def corners(self):
        x, y, th = self.pose
        pts = []
        for a in (-0.040, 0.1325, 0.305):
            for b in (-0.0985, 0.0, 0.0985):
                if a == 0.1325 and b == 0.0:
                    continue
                pts.append((x + a * math.cos(th) - b * math.sin(th), y + a * math.sin(th) + b * math.cos(th)))
        return np.array(pts)


def run_car(line, ctrl, gm, laps=4, dead=0.10, loop_lat=0.05, pose_hz=30.0, drop=None, dt_ctrl=0.05, **car_kw):
    """Closed loop on CarSim: controller at 1/dt_ctrl Hz with the pose of pose_hz (age known), command -> dead time ->
    CarSim. XTE on the true pose. Returns ok, laps, flying lap, XTE, clearance, collisions."""
    car = CarSim(line.x[0], line.y[0], line.yaw[0], **car_kw)
    nd = int(round((dead + loop_lat) / car.dt))
    q = [(0.0, 0.0)] * nd
    cmd, last, t, kp, lap, t0, xte, clr, coll, stopped, inc, kl = (0.0, 0.0), 0.0, 0.0, 0, [], None, [], 9.0, 0, \
        False, False, None
    meas, t_meas, i = None, -1.0, 0
    nctrl = int(round(dt_ctrl / car.dt))
    tmax = laps * line.L / 0.5 + 20
    vmax = 0.0
    while len(lap) < laps and t < tmax:
        if t - t_meas >= 1.0 / pose_hz - 1e-9 and not (drop and drop[0] <= t % drop[2] < drop[0] + drop[1]):
            meas, t_meas = (car.pose, car.v, car.vy - CAR['lr'] * car.r, car.r), t
        if i % nctrl == 0:
            (x, y, th), v, vy, r = meas
            if getattr(ctrl, 'name', '') == 'mpc':
                out, e, h = ctrl(x, y, th, v, vy=None, r=r, age=t - t_meas)
            else:
                out, e, h = ctrl(x, y, th, v)
            kt = line.nearest(car.pose[0], car.pose[1], kl)
            xte.append(line.errors(kt, *car.pose)[0])
            if out is None:
                stopped = True
            else:
                cmd, last = (out[0], out[1]), t
            kl = kt
            if kl < kp and kp - kl > line.n / 2:
                if t0 is not None:
                    lap.append(t - t0)
                t0 = t
            if t0 is None and car.v > 0.05:
                t0 = t
            kp = kl
        st, sp = cmd if (t - last) < 0.25 and not stopped else (0.0, 0.0)
        st = max(-SHIM['right'], min(SHIM['left'], st))
        q.append((st, sp))
        std, spd = q.pop(0)
        car.step(std, spd)
        vmax = max(vmax, car.v)
        t += car.dt
        i += 1
        if i % 10 == 0:
            cpts = car.corners()
            c = float(gm.clear(cpts[:, 0], cpts[:, 1]).min())
            clr = min(clr, c)
            hit = c < gm.res * 0.6
            if hit and not inc:
                coll += 1
            inc = hit
        if stopped and car.v < 0.05:
            break
    xa = np.abs(np.array(xte)) if xte else np.zeros(1)
    fly = lap[1:]
    return dict(ok=len(lap) >= laps and not stopped and coll == 0, laps=len(lap),
                fly=round(float(np.mean(fly)), 2) if fly else None, xmax=round(float(xa.max()), 3),
                xmean=round(float(np.mean(xa[len(xa) // 3:])), 3), clr=round(clr, 3), coll=coll, vmax=round(vmax, 2))


CAR_LINE = 'results_formula/ga_formula_line_C_3mps_lat1p5.csv'


def car_mpc(line, **kw):
    """The MPC set up for the UJ car (CAR model, measured steering chain, 50 ms loop latency on top)."""
    a = dict(CAR_TUNING, p=CAR, delay=CAR_DELAY_S, tau=CAR_STEER['tau_s'])
    a.update(kw)
    return MPC(line, **a)


CAR_LINES = dict(hall=CAR_LINE, technical='results_gym_technical/ga_line_D_3mps_lat3.csv')


def car_check(speeds=(1.5, 2.0, 2.5, 3.0), a_lat=3.0, extra=None, track='hall'):
    """PP (car settings: Ld 0.6-1.6, stop 0.4 m / 35 deg, its best steer_delay_s 0.25) vs MPC on CarSim, the
    track's line, each speed, nominal car and the car with the 13 Dec defects (gain 1.15, play 0.03 rad, offset
    +0.03 rad)."""
    gm = load_map(str(MAPS[track]))
    rows = []
    cars = [('nominal car', dict()), ('car with 13 Dec defects', dict(gain=1.15, play=0.03, offset=0.03))]
    if extra:
        cars += extra
    for cname, ck in cars:
        for v in speeds:
            res = []
            for kind in ('pp', 'pp-comp', 'mpc'):
                ln = Line(HERE / CAR_LINES[track])
                ln.profile_pp(v, a_lat, 2.0, 2.0)
                c = (PurePursuit(ln, wheelbase=0.26) if kind == 'pp' else
                     PurePursuit(ln, wheelbase=0.26, comp=0.25) if kind == 'pp-comp' else car_mpc(ln))
                res.append(run_car(ln, c, gm, **ck))
            rows.append((cname, v, res))
            print('%-26s %.1f m/s | ' % (cname, v) + ' | '.join(
                '%-7s %s %5s s XTE %.2f/%.3f clr %.2f' % (k, 'ok ' if r['ok'] else 'DNF', r['fly'], r['xmax'], r['xmean'],
                                                       r['clr']) for k, r in zip(('PP', 'PP-comp', 'MPC'), res)),
                  flush=True)
    return rows


def delay_table(track='technical', v=3.0):
    """16 Dec finding: what matters most on the car is telling the MPC the right delay. Max XTE [m] on CarSim (13 Dec
    defects off), the track's line at v, for the delay the MPC assumes (rows) vs the car's true command -> wheel ->
    pose delay (columns); X = did not finish."""
    gm = load_map(str(MAPS[track]))
    trues = (0.10, 0.15, 0.20, 0.25, 0.30)
    print('%s, %.1f m/s, max XTE [m]; columns = true delay [s]' % (track, v))
    print('assumed  ' + '  '.join('%6.2f' % x for x in trues))
    for asm in (0.10, 0.15, 0.20, 0.25, 0.30):
        row = []
        for true in trues:
            ln = Line(HERE / CAR_LINES[track])
            ln.profile_pp(v, 3.0, 2.0, 2.0)
            r = run_car(ln, car_mpc(ln, delay=asm), gm, dead=true - 0.05)
            row.append('%6s' % (('%.2f' % r['xmax']) if r['ok'] else 'X'))
        print('  %.2f   ' % asm + '  '.join(row), flush=True)


# ---------------------------------------------------------------- the car's own driver code in the Gym car --------
def car_driver(car_repo, wheelbase=0.33):
    """import the car repo's pure_pursuit_driver (the file that runs on the Jetson), set up like pp_sim_fast.py:
    speed ceiling raised, the Gym car's wheelbase. SIMULATION ONLY."""
    p = str(Path(car_repo).expanduser() / 'tools/real_car_tests')
    if p not in sys.path:
        sys.path.insert(0, p)
    import pure_pursuit_driver as ppd
    ppd.SPEED_CEILING = 9.0
    get0 = getattr(ppd.vp, '_get0', ppd.vp.get)
    ppd.vp._get0 = get0
    ppd.vp.get = lambda cfg, key, *a, **k: wheelbase if key == 'vehicle.wheelbase_m' else get0(cfg, key, *a, **k)
    return ppd


def run_tracker(ppd, csv, params, gm, laps=4, delay=0.30, offset=0.0, play=0.0, dt_ctrl=0.05):
    """The car's Tracker (PP or its MPC, with every PP stop check and the accel ramp) driving GymCar through the
    relay's delay / offset / play and the shim's caps; the mux's command TTL (0.22 s) stops the car for good when the
    driver stops publishing. Returns ok, laps, flying lap, true XTE, clearance, collisions, stop reasons."""
    path = ppd.load_path(str(csv))
    tr = ppd.Tracker(path, params)
    ln = Line(csv)
    car = GymCar(ln.x[0], ln.y[0], ln.yaw[0])
    nd = int(round(delay / car.dt))
    q = [(0.0, 0.0)] * nd
    cmd, last, t, kp, lap, t0, xte, clr, coll, inc, kl = (0.0, 0.0), 0.0, 0.0, 0, [], None, [], 9.0, 0, False, None
    stops, stopped, wheel, i = {}, False, 0.0, 0
    nctrl = int(round(dt_ctrl / car.dt))
    tmax = laps * ln.L / 0.5 + 20
    while len(lap) < laps and t < tmax:
        if i % nctrl == 0:
            x, y, th = car.pose
            r = tr.step((x, y, th), car.v, t, pose_age=0.02, yaw_rate=car.s[5])
            if r['publish']:
                cmd, last = (r['steer'], r['speed']), t
            elif r['reason']:
                stops[r['reason']] = stops.get(r['reason'], 0) + 1
            kt = ln.nearest(x, y, kl)
            xte.append(ln.errors(kt, x, y, th)[0])
            kl = kt
            if kl < kp and kp - kl > ln.n / 2:
                if t0 is not None:
                    lap.append(t - t0)
                t0 = t
            if t0 is None and car.v > 0.05:
                t0 = t
            kp = kl
        if t - last > 0.22:
            stopped = True                      # mux: command TTL -> STOP, latched
        st, sp = (0.0, 0.0) if stopped else cmd
        q.append((st, sp))
        std, spd = q.pop(0)
        if offset or play:
            if std > wheel + play:
                wheel = std - play
            elif std < wheel - play:
                wheel = std + play
            std = wheel + offset
        std = max(-SHIM['right'], min(SHIM['left'], std))
        car.step(std, spd)
        t += car.dt
        i += 1
        if i % 5 == 0:
            c = gm.clear(car.corners()[:, 0], car.corners()[:, 1])
            cm = float(c.min())
            clr = min(clr, cm)
            hit = cm < gm.res * 0.6
            if hit and not inc:
                coll += 1
            inc = hit
        if stopped and car.v < 0.05:
            break
    xa = np.abs(np.array(xte)) if xte else np.zeros(1)
    fly = lap[1:]
    return dict(ok=len(lap) >= laps and not stopped and coll == 0, laps=len(lap),
                fly=round(float(np.mean(fly)), 2) if fly else None, xmax=round(float(xa.max()), 3),
                xrms=round(float(np.sqrt(np.mean(xa ** 2))), 3), clr=round(clr, 3), coll=coll, stops=stops,
                offset_est=None if getattr(tr, 'mpc', None) is None else round(tr.mpc.bias, 4))


# The 'technical' map (the hard one) with the car's driver code: the T-* runs of run_gym_suite.py
T_LINE = 'results_gym_technical/ga_line_D_3mps_lat3.csv'
T_PROFILE = dict(a_lat_mps2=3.0, a_accel_mps2=2.0, a_brake_mps2=2.0)
T_MPC = dict(controller='mpc', mpc_delay_s=0.30, mpc_tau_s=0.05, mpc_ref_x_m=0.0)   # the Gym's chain / servo / pose


def t_runs():
    """(name, speed, driver params, relay offset, relay play) of the T-* Gym runs"""
    out = []
    for v in (2.0, 2.5, 3.0):
        out.append(('T-%.1f-pp' % v, v, {}, 0.0, 0.0))
        out.append(('T-%.1f-pp-comp' % v, v, dict(steer_delay_s=0.25), 0.0, 0.0))
        out.append(('T-%.1f-mpc' % v, v, dict(T_MPC), 0.0, 0.0))
    for v in (2.0, 3.0):
        out.append(('T-%.1f-pp-comp-defects' % v, v, dict(steer_delay_s=0.25), 0.03, 0.03))
        out.append(('T-%.1f-mpc-defects' % v, v, dict(T_MPC), 0.03, 0.03))
    out.append(('T-2.0-shadow', 2.0, dict(T_MPC, controller='mpc_shadow'), 0.0, 0.0))
    return out


def technical(car_repo, laps=4):
    """offline predictions of the T-* runs with the car's own driver code (needs the car repo)"""
    ppd = car_driver(car_repo)
    gm = load_map(str(MAPS['technical']))
    for name, v, prm, off, play in t_runs():
        params = dict(T_PROFILE, speed_profile=True, v_max_mps=v, speed_mps=v, **prm)
        r = run_tracker(ppd, HERE / T_LINE, params, gm, laps=laps, offset=off, play=play)
        print('%-26s %s lap %5s s, XTE max %.2f / RMS %.3f m, clearance %.2f m, collisions %d, stops %s%s' % (
            name, 'clean' if r['ok'] else 'FAIL ', r['fly'], r['xmax'], r['xrms'], r['clr'], r['coll'],
            r['stops'] or '-', '' if r['offset_est'] is None else ', offset found %+.3f' % r['offset_est']), flush=True)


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
    ap.add_argument('cmd', choices=['validate', 'defects', 'car', 'technical', 'delay'])
    ap.add_argument('--laps', type=int, default=3)
    ap.add_argument('--track', default='hall', choices=sorted(MAPS))
    ap.add_argument('--car-repo', default='~/f1tenth_uj_car')
    a = ap.parse_args()
    if a.cmd == 'validate':
        validate(a.laps)
    elif a.cmd == 'defects':
        defects()
    elif a.cmd == 'car':
        car_check(track=a.track)
    elif a.cmd == 'technical':
        technical(a.car_repo)
    elif a.cmd == 'delay':
        delay_table(a.track)


if __name__ == '__main__':
    main()
