"""Car-copy loop (P12, S6): a simulated car that behaves like the real one, without ROS.

Closed loop: world (walls + boxes, some appear late) -> 30 Hz LiDAR scan with silent beams -> driver at 20 Hz
(the team's reactive_driver.Driver, any mode) -> mux at 20 Hz (the team's swept_path_guard + auto_path_gate;
a failed check latches STOP) -> car (measured brakes, delayed steering with a servo rate and play) -> pose.

The driver, guard and gate are passed in, so this file has no dependency on the car repo; the runner
(car_copy_run.py) imports the team's real code from F1TENTH_CAR_REPO.

Car numbers (SPRINT.md speed band): brake command -> rest 0.16-0.17 m at 0.5, 0.25-0.28 m at 0.7, 0.44-0.45 m
at 1.0 m/s (5 Dec), 0.69 m at 1.40 m/s (6 Dec). Least-squares fit of d = v t0 + v^2 / (2 a): t0 0.27 s,
a 3.06 m/s^2 (max error 0.014 m over the four).
"""
from dataclasses import dataclass, field
import math
from types import SimpleNamespace

import numpy as np

# Beam layout of the team's synthetic scan (reactive_driver.raycast): full circle, 1440 beams, angle_min -pi,
# beams outside the LakiBeam field of view (-135.75 .. +134.25 deg) = inf.
N_BEAMS = 1440
ANGLE_MIN = -math.pi
ANGLE_INC = 2.0 * math.pi / N_BEAMS
FOV_DEG = (-135.75, 134.25)


@dataclass
class CarParams:
    wheelbase: float = 0.26            # m, physical_path_guard.WHEELBASE_M
    lidar_x: float = 0.215             # m ahead of the rear axle
    body_rear: float = -0.04           # m, rear-axle frame (physical_path_guard REAR_BODY_X_M)
    body_front: float = 0.305          # m (FRONT_BODY_X_M)
    body_half_width: float = 0.155     # m: 0.31 m car incl. wheels (wider than the guard's 0.0985 chassis)
    brake_dead_s: float = 0.27         # s, speed command -> wheels start to slow (fit, see module text)
    brake_decel: float = 3.06          # m/s^2 (fit)
    accel: float = 1.0                 # m/s^2, speeding up (the drivers ramp at 0.5 anyway)
    steer_delay_s: float = 0.15        # s, extra steering delay (servo + converter); 0.35 = slow case
    steer_rate: float = 3.0            # rad/s, servo speed
    steer_play: float = 0.02           # rad, total backlash band
    max_left: float = 0.349            # rad
    max_right: float = 0.315           # rad


def stop_distance(v, p=CarParams()):
    """Brake command -> rest distance (m) from speed v (m/s) for this car model."""
    v = abs(float(v))
    return v * p.brake_dead_s + v * v / (2.0 * p.brake_decel)


class _Delay:
    """Value commanded at time t, read back `delay` seconds later (0 before the first command)."""

    def __init__(self, delay):
        self.delay, self.buf = float(delay), []

    def push(self, t, value):
        self.buf.append((t, value))

    held = 0.0

    def get_held(self, t):
        """The last value commanded at least `delay` s before t (held between commands)."""
        cut = t - self.delay + 1e-9
        while self.buf and self.buf[0][0] <= cut:
            self.held = self.buf.pop(0)[1]
        return self.held


class Car:
    """Kinematic bicycle about the rear axle with the measured speed and steering behaviour."""

    def __init__(self, pose, p=CarParams(), v0=0.0):
        self.p = p
        self.x, self.y, self.yaw = map(float, pose)
        self.v = float(v0)
        self.servo = 0.0      # servo horn angle
        self.wheel = 0.0      # road-wheel angle (servo minus play)
        self.v_cmd = _Delay(p.brake_dead_s)
        self.d_cmd = _Delay(p.steer_delay_s)
        self.v_cmd.held = float(v0)

    def command(self, t, speed, steer):
        self.v_cmd.push(t, float(speed))
        self.d_cmd.push(t, float(steer))

    def step(self, t, dt):
        p = self.p
        vt = self.v_cmd.get_held(t)
        if vt < self.v:
            self.v = max(vt, self.v - p.brake_decel * dt)
        else:
            self.v = min(vt, self.v + p.accel * dt)
        dt_ = max(-p.max_right, min(p.max_left, self.d_cmd.get_held(t)))
        step = p.steer_rate * dt
        self.servo += max(-step, min(step, dt_ - self.servo))
        half = 0.5 * p.steer_play
        if self.servo - self.wheel > half:
            self.wheel = self.servo - half
        elif self.wheel - self.servo > half:
            self.wheel = self.servo + half
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt
        self.yaw += self.v / p.wheelbase * math.tan(self.wheel) * dt

    @property
    def pose(self):
        return self.x, self.y, self.yaw


@dataclass
class Box:
    x: float
    y: float
    half: float = 0.125              # 0.25 m box
    appear_m: float = None           # None = there from the start; else appears when the car's front is this close
    gone_after: float = None         # s: the box is taken away at this time (None = stays)
    shown: bool = False
    gone: bool = False

    def segments(self):
        h = self.half
        c = [(self.x - h, self.y - h), (self.x + h, self.y - h), (self.x + h, self.y + h), (self.x - h, self.y + h)]
        return np.array([(*c[i], *c[(i + 1) % 4]) for i in range(4)])


def dropouts(r, rate, run, rng):
    """Silent beams: runs of `run` beams (mean) start at a fraction `rate` of beams -> copy of r with inf there."""
    r = np.array(r, dtype=float)
    if rate <= 0.0:
        return r
    starts = np.flatnonzero(rng.random(r.size) < rate)
    lens = rng.geometric(1.0 / max(1.0, run), size=starts.size)
    for s, n in zip(starts, lens):
        r[s:s + n] = np.inf
    return r


def raycast(segs, pose, lidar_x=0.215, rmax=30.0):
    """Ranges (N_BEAMS,) of a laser lidar_x ahead of the rear axle at pose, walls = segments (M, 4)."""
    x, y, th = pose
    ox, oy = x + lidar_x * math.cos(th), y + lidar_x * math.sin(th)
    ang = ANGLE_MIN + ANGLE_INC * np.arange(N_BEAMS)
    dx, dy = np.cos(th + ang)[:, None], np.sin(th + ang)[:, None]
    P, E = segs[:, :2], segs[:, 2:] - segs[:, :2]
    wx, wy = P[:, 0] - ox, P[:, 1] - oy
    den = dx * E[:, 1] - dy * E[:, 0]
    with np.errstate(divide='ignore', invalid='ignore'):
        t = (wx * E[:, 1] - wy * E[:, 0]) / den
        u = (wx * dy - wy * dx) / den
    hit = (np.abs(den) > 1e-12) & (t > 1e-6) & (u >= 0) & (u <= 1)
    r = np.where(hit, t, np.inf).min(axis=1, initial=np.inf)
    deg = np.degrees(ang)
    r[(deg < FOV_DEG[0]) | (deg > FOV_DEG[1]) | (r > rmax)] = np.inf
    return r


def _sample(segs, step=0.01):
    pts = []
    for x0, y0, x1, y1 in segs:
        n = max(2, int(math.hypot(x1 - x0, y1 - y0) / step) + 1)
        t = np.linspace(0.0, 1.0, n)
        pts.append(np.c_[x0 + t * (x1 - x0), y0 + t * (y1 - y0)])
    return np.vstack(pts) if pts else np.zeros((0, 2))


def body_clearance(pts, pose, p=CarParams()):
    """Smallest distance (m) from points (K, 2) to the car body rectangle; 0 = touching or inside."""
    if len(pts) == 0:
        return math.inf
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    dx, dy = pts[:, 0] - x, pts[:, 1] - y
    bx, by = c * dx + s * dy, -s * dx + c * dy
    ex = np.maximum(np.maximum(p.body_rear - bx, bx - p.body_front), 0.0)
    ey = np.maximum(np.abs(by) - p.body_half_width, 0.0)
    return float(np.min(np.hypot(ex, ey)))


class World:
    """Walls (M, 4) + boxes; silent beams at `dropout_rate` (run length `dropout_run` beams)."""

    def __init__(self, walls, boxes=(), dropout_rate=0.0, dropout_run=4.0, seed=0, p=CarParams()):
        self.walls = np.asarray(walls, dtype=float).reshape(-1, 4)
        self.boxes = list(boxes)
        self.rate, self.run = float(dropout_rate), float(dropout_run)
        self.rng = np.random.default_rng(seed)
        self.p = p
        self._wall_pts = _sample(self.walls)
        self._box_pts = {}

    def update(self, pose, t=None):
        """Show pop-up boxes whose distance from the car front is <= appear_m; take away boxes whose gone_after
        time has come. -> boxes shown now."""
        x, y, th = pose
        fx, fy = x + self.p.body_front * math.cos(th), y + self.p.body_front * math.sin(th)
        new = []
        for b in self.boxes:
            if t is not None and b.gone_after is not None and t >= b.gone_after:
                b.shown, b.gone = False, True
            if b.gone:
                continue
            if not b.shown and (b.appear_m is None or math.hypot(b.x - fx, b.y - fy) - b.half <= b.appear_m):
                b.shown = True
                new.append(b)
        return new

    def segments(self):
        shown = [b.segments() for b in self.boxes if b.shown]
        return np.vstack([self.walls] + shown) if shown else self.walls

    def scan(self, pose):
        r = dropouts(raycast(self.segments(), pose, self.p.lidar_x), self.rate, self.run, self.rng)
        return SimpleNamespace(angle_min=ANGLE_MIN, angle_increment=ANGLE_INC, range_min=0.0, range_max=100.0,
                               ranges=r.tolist())

    def clearance(self, pose):
        """(wall clearance, box clearance) in m; boxes not shown yet still count (the car can hit a box it
        has not seen)."""
        x, y, _ = pose
        near = self._wall_pts[np.hypot(self._wall_pts[:, 0] - x, self._wall_pts[:, 1] - y) < 1.0]
        cw = body_clearance(near, pose, self.p)
        cb = math.inf
        for i, b in enumerate(self.boxes):
            if not b.gone and math.hypot(b.x - x, b.y - y) < 1.2:
                pts = self._box_pts.setdefault(i, _sample(b.segments()))
                cb = min(cb, body_clearance(pts, pose, self.p))
        return cw, cb


@dataclass
class RunResult:
    outcome: str                   # DONE, CONTACT, GUARD_STOP, DRIVER_STOP, TIMEOUT
    t: float
    reason: str = None             # guard / driver reason of a stop
    min_wall_m: float = math.inf
    min_box_m: float = math.inf
    v_max: float = 0.0
    stop_v: float = None           # speed when the stop was latched
    mux_latched: str = None        # the mux latched STOP (reason), also after a driver stop
    pose: tuple = None
    log: list = field(default_factory=list)


def run(driver, world, car, guard, gate, done, t_max=120.0, dt=0.01, scan_hz=30.0, ctrl_hz=20.0,
        max_speed=1.5, low_visibility=False, log_every=0):
    """Closed loop until done(car) is true, a contact, a latched stop (after the car is at rest) or t_max.

    driver.decide(scan, now, mux_mode) -> dict(speed, steer, latch, ...)  (team reactive_driver.Driver)
    guard(scan, speed, steer) -> dict(ready, reason, ...)                  (team swept_path_guard)
    gate(path, low_visibility) -> (ready, waived, reason)                  (team auto_path_gate)
    """
    p = car.p
    res = RunResult('TIMEOUT', 0.0)
    scan, next_scan, next_ctrl = None, 0.0, 0.0
    mode, stop_kind = 'AUTO_ACTIVE', None
    k, t = 0, 0.0
    while t < t_max:
        world.update(car.pose, t)
        if t >= next_scan - 1e-9:
            scan = world.scan(car.pose)
            scan.pose, scan.stamp = car.pose, t        # pose at the scan stamp (a driver may use it, N3c)
            next_scan += 1.0 / scan_hz
        if t >= next_ctrl - 1e-9:
            next_ctrl += 1.0 / ctrl_hz
            out = driver.decide(scan, t, mode)
            v_req, d_req = float(out['speed']), float(out['steer'])
            if mode == 'AUTO_ACTIVE':
                if out.get('latch') and stop_kind is None:
                    stop_kind, res.reason, res.stop_v = 'DRIVER_STOP', out['latch'], car.v
                # As physical_drive_mux.py: the swept-path check runs on EVERY AUTO command, speed 0 included, and
                # evaluate_request checks it before ZERO_REQUEST -> a failed check latches STOP even while the
                # driver asks for 0 (e.g. stopped in front of a box). Re-arming is the operator's job.
                ready, _, why = gate(guard(scan, max(0.0, v_req), d_req), low_visibility)
                if not ready:
                    mode = 'STOP'
                    res.mux_latched = why
                    if stop_kind is None:
                        stop_kind, res.reason, res.stop_v = 'GUARD_STOP', why, car.v
            if mode == 'AUTO_ACTIVE' and v_req > 1e-5:
                car.command(t, min(v_req, max_speed), max(-p.max_right, min(p.max_left, d_req)))
            else:
                car.command(t, 0.0, car.wheel if mode == 'STOP' else d_req)
            if log_every and k % log_every == 0:
                res.log.append((round(t, 2), round(car.x, 3), round(car.y, 3), round(car.v, 3),
                                round(car.wheel, 3), out.get('selection'), mode))
        car.step(t, dt)
        t += dt
        k += 1
        res.v_max = max(res.v_max, car.v)
        cw, cb = world.clearance(car.pose)
        res.min_wall_m, res.min_box_m = min(res.min_wall_m, cw), min(res.min_box_m, cb)
        if cw <= 0.0 or cb <= 0.0:
            res.outcome, res.reason = 'CONTACT', ('BOX' if cb <= 0.0 else 'WALL')
            break
        if stop_kind and car.v <= 1e-6:
            res.outcome = stop_kind
            break
        if stop_kind is None and done(car):
            res.outcome = 'DONE'
            break
    res.t, res.pose = round(t, 2), car.pose
    return res


# ---------------------------------------------------------------- worlds

def polyline_offset(pts, off):
    """Closed polyline (N, 2) -> the polyline shifted `off` m to the left (+) / right (-) of travel."""
    nxt, prv = np.roll(pts, -1, axis=0), np.roll(pts, 1, axis=0)
    tan = nxt - prv
    tan /= np.hypot(tan[:, 0], tan[:, 1])[:, None]
    nrm = np.c_[-tan[:, 1], tan[:, 0]]
    return pts + off * nrm


def closed_segments(pts):
    return np.c_[pts, np.roll(pts, -1, axis=0)]


def rounded_rect(W=7.6, H=4.75, radii=(1.05, 0.8, 1.05, 1.05), clockwise=True, step=0.05):
    """Rectangle-shaped closed centreline, x in [0, W], y in [0, H], corners rounded with radii (bottom-right,
    top-right, top-left, bottom-left). Default: 23.0 m long like the team's 5 Dec path (23.045 m), three bends
    R 1.05 m and one R 0.80 m (the 5 Dec hairpin: kappa 1.242 = 99 % of the right lock), driven clockwise so the
    bends are right turns (the smaller lock, 0.315 rad). Starts mid bottom straight. -> (N, 2) points.
    NOT the team's track (its map is not in the repo): same length, lane and tightest bend only."""
    corners = [((W - radii[0], radii[0]), -math.pi / 2, radii[0]), ((W - radii[1], H - radii[1]), 0.0, radii[1]),
               ((radii[2], H - radii[2]), math.pi / 2, radii[2]), ((radii[3], radii[3]), math.pi, radii[3])]
    pts = []

    def straight(px, py, sx, sy):
        L = math.hypot(sx - px, sy - py)
        return [(px + (sx - px) * s / L, py + (sy - py) * s / L) for s in np.arange(step, L - step / 2, step)]
    for (cx, cy), a0, R in corners:
        sx, sy = cx + R * math.cos(a0), cy + R * math.sin(a0)
        if pts:
            pts += straight(*pts[-1], sx, sy)
        n = max(3, int(round(R * math.pi / 2 / step)) + 1)
        pts += [(cx + R * math.cos(th), cy + R * math.sin(th)) for th in np.linspace(a0, a0 + math.pi / 2, n)]
    pts += straight(*pts[-1], *pts[0])
    pts = np.array(pts)
    i0 = int(np.argmin(np.hypot(pts[:, 0] - W / 2, pts[:, 1])))
    pts = np.roll(pts, -i0, axis=0)
    return pts[::-1].copy() if clockwise else pts


def start_pose(centre):
    """Pose on the first centreline point, facing the next one."""
    (x0, y0), (x1, y1) = centre[0], centre[1]
    return float(x0), float(y0), math.atan2(y1 - y0, x1 - x0)


def track_world(centre, lane=1.1, **kw):
    """Closed track: walls lane/2 left and right of the centreline."""
    walls = np.vstack([closed_segments(polyline_offset(centre, +lane / 2)),
                       closed_segments(polyline_offset(centre, -lane / 2))])
    return World(walls, **kw)


def corridor_world(length=12.0, lane=1.6, **kw):
    """Straight corridor along +x from x = -1 to length, walls at y = +-lane/2, closed at both ends."""
    h = lane / 2
    walls = np.array([(-1.0, -h, length, -h), (-1.0, h, length, h), (-1.0, -h, -1.0, h), (length, -h, length, h)])
    return World(walls, **kw)


class Progress:
    """Distance travelled along a closed centreline (m), robust to the wrap at the start."""

    def __init__(self, centre):
        self.c = np.asarray(centre)
        seg = np.hypot(*np.diff(np.vstack([self.c, self.c[:1]]), axis=0).T)
        self.S = np.concatenate([[0.0], np.cumsum(seg)])[:-1]
        self.L = float(seg.sum())
        self.last, self.s = None, 0.0

    def update(self, x, y):
        i = int(np.argmin(np.hypot(self.c[:, 0] - x, self.c[:, 1] - y)))
        if self.last is not None:
            ds = (self.S[i] - self.S[self.last]) % self.L
            if ds > self.L / 2:
                ds -= self.L
            self.s += ds
        self.last = i
        return self.s
