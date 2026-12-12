"""12 Dec: our FTG drove the real car (run 20261212_140041, 0.3 m/s, mode ftg) and the team's swept-path guard stopped
it twice in the first hairpin: the pursuit steering (lidar_x 0.215, wheelbase 0.26, pursuit_max_dist 1.2) asked for
only 0.13-0.16 rad, and the guard passes there only from about 0.20 rad (results/ftg-live-20261212.md).

These tests keep that corner in the test set:
  A. the two real scans at the stop poses -> today's settings stay under the guard's pass level, the 0.6 m pursuit
     distance reaches it, and the wall push adds more (no car repo needed);
  B. the two-sided wall push itself (off by default, cancels in a narrow lane, pushes away from the closer wall);
  C. with the car repo (F1TENTH_CAR_REPO): the team guard at the stop poses, and the closed loop through the hairpin
     (team Driver + guard + gate, car-copy car) for today's settings and the fix.

Data: tests/behavior/data/hairpin_20261212.npz = the corner as an occupancy grid (EKF frame, rebuilt from the run's own
scans, holes closed, hall closed 3 m past the finish), the two real scans, the stop poses and the start pose.
"""
import math
import os
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools" / "behavior"))
import ftg_core as F  # noqa: E402

DATA = np.load(Path(__file__).parent / "data" / "hairpin_20261212.npz")
SCANS = DATA["stop_scans"].astype(float)
ANG = float(DATA["scan_angle_min"]) + float(DATA["scan_angle_inc"]) * np.arange(SCANS.shape[1])
GUARD_PASS_RAD = 0.20          # the team guard passes from here at both stop poses (C checks it)


def car_ftg(**kw):
    """FtgParams exactly as reactive_driver.ftg_params builds them on the car (70a3019 defaults)."""
    p = dict(fov_deg=180.0, max_range=10.0, smooth_n=5, car_radius=0.25, min_free=1.0, aim_mode="centre",
             max_steer=0.349, disparity_threshold=0.3, disparity_half_width=0.25, no_return_free=False,
             fill_unknown_max=6, steer_mode="pursuit", lidar_x=0.215, wheelbase=0.26, pursuit_max_dist=1.2)
    p.update(kw)
    return F.FtgParams(**p)


def steer_at(i, **kw):
    st, info = F.ftg_desired(ANG, SCANS[i], car_ftg(**kw))
    assert st is not None, info
    return st


class RealStopScans(unittest.TestCase):
    """A: the scans the car saw 0.05 s before each guard stop."""

    def test_today_too_gentle(self):
        for i in (0, 1):
            self.assertLess(steer_at(i), 0.17, "stop %d" % (i + 1))     # car: 0.134 / 0.16 commanded

    def test_pursuit_06_reaches_guard_pass(self):
        for i in (0, 1):
            st = steer_at(i, pursuit_max_dist=0.6)
            self.assertGreaterEqual(st, GUARD_PASS_RAD, "stop %d: %.3f" % (i + 1, st))
            self.assertGreater(st, steer_at(i) * 1.4)

    def test_wall_push_adds(self):
        for i in (0, 1):
            base = steer_at(i, pursuit_max_dist=0.6)
            st = steer_at(i, pursuit_max_dist=0.6, wall_push_dist=1.0, wall_push_gain=0.35)
            self.assertGreater(st, base + 0.05, "stop %d" % (i + 1))
            self.assertLessEqual(st, 0.349)

    def test_push_off_is_unchanged(self):
        for i in (0, 1):
            self.assertEqual(steer_at(i, wall_push_dist=0.0, wall_push_gain=5.0), steer_at(i))


def lane_scan(left, right, end=8.0):
    """Car in a straight lane, left wall `left` m and right wall `right` m from the laser, end wall `end` m ahead."""
    s, c = np.sin(ANG), np.cos(ANG)
    with np.errstate(divide="ignore", invalid="ignore"):
        side = np.where(s > 1e-9, left / s, np.where(s < -1e-9, right / -s, np.inf))
        front = np.where(c > 1e-9, end / c, np.inf)
    return np.minimum(side, front)


class WallPush(unittest.TestCase):
    """B: F5c wall_push."""

    P = car_ftg(wall_push_dist=1.0, wall_push_gain=0.35)

    def test_off_by_default(self):
        self.assertEqual(F.FtgParams().wall_push_dist, 0.0)
        self.assertEqual(F.wall_push(ANG, lane_scan(0.3, 0.3), F.FtgParams()), 0.0)

    def test_cancels_centred_in_narrow_lane(self):
        for w in (1.0, 1.6):          # both walls inside the push distance
            self.assertAlmostEqual(F.wall_push(ANG, lane_scan(w / 2, w / 2), self.P), 0.0, places=6)

    def test_pushes_away_from_the_closer_wall(self):
        right_close = F.wall_push(ANG, lane_scan(1.0, 0.6), self.P)
        left_close = F.wall_push(ANG, lane_scan(0.6, 1.0), self.P)
        self.assertGreater(right_close, 0.1)                 # + = left, away from the right wall
        self.assertAlmostEqual(left_close, -right_close, places=6)

    def test_no_push_in_a_wide_lane(self):
        self.assertEqual(F.wall_push(ANG, lane_scan(1.25, 1.25), self.P), 0.0)    # 2.5 m lane, centred

    def test_small_offset_no_sign_flip(self):
        """1.6 m lane, car 2 cm either side of the centre: small push back to the centre, never a full flip."""
        a = F.wall_push(ANG, lane_scan(0.82, 0.78), self.P)
        b = F.wall_push(ANG, lane_scan(0.78, 0.82), self.P)
        self.assertGreater(a, 0.0)
        self.assertLess(b, 0.0)
        self.assertLess(abs(a), 0.03)

    def test_ftg_desired_and_step_use_it(self):
        sc = lane_scan(1.0, 0.5)
        p_off, p_on = car_ftg(), car_ftg(wall_push_dist=1.0)
        self.assertGreater(F.ftg_desired(ANG, sc, p_on)[0], F.ftg_desired(ANG, sc, p_off)[0] + 0.1)
        s_off = F.ftg_step(sc, float(ANG[0]), float(ANG[1] - ANG[0]), p_off).steer
        s_on = F.ftg_step(sc, float(ANG[0]), float(ANG[1] - ANG[0]), p_on).steer
        self.assertGreater(s_on, s_off + 0.1)


CAR = Path(os.environ["F1TENTH_CAR_REPO"]).expanduser() if os.environ.get("F1TENTH_CAR_REPO") else None


class GridWorld:
    """The saved corner for car_copy_core.run (World interface: update, scan, clearance)."""

    def __init__(self):
        from car_copy_core import ANGLE_MIN, ANGLE_INC, N_BEAMS, FOV_DEG, CarParams
        shape = tuple(int(v) for v in DATA["occ_shape"])
        self.occ = np.unpackbits(DATA["occ"])[: shape[0] * shape[1]].reshape(shape).astype(bool)
        self.res = float(DATA["res"])
        self.ox, self.oy = (float(v) for v in DATA["origin"])
        ii, jj = np.nonzero(self.occ)
        self.cells = np.c_[self.ox + (ii + 0.5) * self.res, self.oy + (jj + 0.5) * self.res]
        self.p = CarParams()
        self.ang = ANGLE_MIN + ANGLE_INC * np.arange(N_BEAMS)
        deg = np.degrees(self.ang)
        self.fov = (deg >= FOV_DEG[0]) & (deg <= FOV_DEG[1])
        self.steps = np.arange(0.02, 12.0, self.res * 0.5)
        self.meta = (ANGLE_MIN, ANGLE_INC, N_BEAMS)

    def occupied(self, x, y):
        i = np.floor((x - self.ox) / self.res).astype(int)
        j = np.floor((y - self.oy) / self.res).astype(int)
        ok = (i >= 0) & (j >= 0) & (i < self.occ.shape[0]) & (j < self.occ.shape[1])
        out = np.zeros(x.shape, bool)
        out[ok] = self.occ[i[ok], j[ok]]
        return out

    def update(self, pose, t=None):
        return []

    def scan(self, pose):
        x, y, th = pose
        ox, oy = x + self.p.lidar_x * math.cos(th), y + self.p.lidar_x * math.sin(th)
        a = th + self.ang[self.fov]
        hit = self.occupied(ox + np.outer(np.cos(a), self.steps), oy + np.outer(np.sin(a), self.steps))
        r = np.full(self.meta[2], np.inf)
        r[self.fov] = np.where(hit.any(axis=1), self.steps[np.argmax(hit, axis=1)], np.inf)
        return SimpleNamespace(angle_min=self.meta[0], angle_increment=self.meta[1], range_min=0.0,
                               range_max=100.0, ranges=r.tolist())

    def clearance(self, pose):
        from car_copy_core import body_clearance
        x, y, _ = pose
        near = self.cells[np.hypot(self.cells[:, 0] - x, self.cells[:, 1] - y) < 1.0]
        return body_clearance(near, pose, self.p), math.inf


@unittest.skipUnless(CAR and (CAR / "tools/real_car_tests/reactive_driver.py").exists(),
                     "needs the car repo (F1TENTH_CAR_REPO)")
class HairpinWithTeamCode(unittest.TestCase):
    """C: the team's guard and driver in the saved corner."""

    @classmethod
    def setUpClass(cls):
        from car_copy_run import team_code
        Driver, guard, gate, cls.rd = team_code(str(CAR))
        cls.team = SimpleNamespace(Driver=Driver, guard=guard, gate=gate)   # plain functions, not methods
        cls.world = GridWorld()
        cls.has_push = "ftg_wall_push_m" in cls.rd.DEFAULTS

    def test_guard_pass_level_at_the_stop_poses(self):
        for pose in DATA["stop_poses"]:
            sc = self.world.scan(tuple(pose))
            self.assertFalse(self.team.guard(sc, 0.2, 0.134).get("ready"))        # what the car asked for
            self.assertTrue(self.team.guard(sc, 0.2, GUARD_PASS_RAD).get("ready"))

    def lap(self, **kw):
        from car_copy_core import Car, CarParams, run

        class GainCar(Car):              # pessimistic: turns 0.85 x the command, 0.35 s steering delay
            def command(self, t, speed, steer):
                return Car.command(self, t, speed, 0.85 * steer)

        car = GainCar(tuple(DATA["start_pose"]), CarParams(steer_delay_s=0.35))
        drv = self.team.Driver(dict(mode="ftg", speed_mps=0.3, ftg_unknown_speed_mps=0.2, **kw))
        return run(drv, self.world, car, self.team.guard, self.team.gate, lambda c: c.x < -1.5 and c.y > 2.2, t_max=60.0)

    def test_today_runs_close_to_the_outer_wall(self):
        r = self.lap()
        self.assertLess(r.min_wall_m, 0.40, r)       # the car stopped here; the sim passes, but only just

    def test_pursuit_06_keeps_off_the_wall(self):
        r = self.lap(ftg_pursuit_max_dist_m=0.6)
        self.assertEqual(r.outcome, "DONE", r)
        self.assertGreaterEqual(r.min_wall_m, 0.45, r)

    def test_pursuit_06_with_wall_push(self):
        if not self.has_push:
            self.skipTest("car repo without ftg_wall_push_m")
        r = self.lap(ftg_pursuit_max_dist_m=0.6, ftg_wall_push_m=1.0, ftg_wall_push_rad=0.35)
        self.assertEqual(r.outcome, "DONE", r)
        self.assertGreaterEqual(r.min_wall_m, 0.45, r)


if __name__ == "__main__":
    unittest.main()
