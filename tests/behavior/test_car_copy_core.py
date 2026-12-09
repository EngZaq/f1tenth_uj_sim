"""Tests for the car-copy loop (P12, S6). The team-code tests skip without F1TENTH_CAR_REPO."""
import math
import os
import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tools' / 'behavior'))
from car_copy_core import (ANGLE_INC, ANGLE_MIN, N_BEAMS, Box, Car, CarParams, Progress,  # noqa: E402
                           body_clearance, corridor_world, dropouts, raycast, rounded_rect, run, start_pose,
                           stop_distance, track_world)

MEASURED = ((0.5, 0.16, 0.17), (0.7, 0.25, 0.28), (1.0, 0.44, 0.45), (1.4, 0.69, 0.69))   # brake -> rest, m


def brake_from(v, p=CarParams(), dt=0.001):
    car = Car((0.0, 0.0, 0.0), p, v0=v)
    car.command(0.0, 0.0, 0.0)
    t = 0.0
    while car.v > 0.0 and t < 5.0:
        car.step(t, dt)
        t += dt
    return car.x, t


class StaticDriver:
    """Drives straight at v; optional latch after t_latch."""

    def __init__(self, v, steer=0.0, t_latch=None):
        self.v, self.steer, self.t_latch = v, steer, t_latch

    def decide(self, scan, now, mux_mode=None):
        latch = 'DEAD_END' if self.t_latch is not None and now >= self.t_latch else None
        return dict(speed=0.0 if latch else self.v, steer=self.steer, latch=latch, selection='TEST')


def pass_guard(scan, v, d):
    return dict(ready=True, reason='SWEEP_CLEAR')


def gate(path, low_visibility):
    return bool(path['ready']), None, path['reason']


class BrakeModel(unittest.TestCase):
    def test_fit_inside_measured_band(self):
        for v, lo, hi in MEASURED:
            self.assertLess(abs(stop_distance(v) - 0.5 * (lo + hi)), 0.015, v)

    def test_simulated_stop_equals_formula(self):
        for v, _, _ in MEASURED:
            x, _ = brake_from(v)
            self.assertAlmostEqual(x, stop_distance(v), delta=0.003)

    def test_dead_time_before_slowing(self):
        car = Car((0, 0, 0), CarParams(), v0=1.0)
        car.command(0.0, 0.0, 0.0)
        t = 0.0
        while t < 0.25:
            car.step(t, 0.001)
            t += 0.001
        self.assertAlmostEqual(car.v, 1.0)          # still full speed 0.25 s after the brake command

    def test_zero_speed(self):
        self.assertEqual(stop_distance(0.0), 0.0)
        self.assertEqual(brake_from(0.0)[0], 0.0)


class Steering(unittest.TestCase):
    def test_delay_then_rate_limited(self):
        p = CarParams(steer_delay_s=0.35, steer_rate=3.0, steer_play=0.0)
        car = Car((0, 0, 0), p, v0=0.0)
        car.command(0.0, 0.0, 0.3)
        t = 0.0
        while t < 0.34:
            car.step(t, 0.001)
            t += 0.001
        self.assertEqual(car.wheel, 0.0)            # nothing before the delay
        while t < 0.35 + 0.05:
            car.step(t, 0.001)
            t += 0.001
        self.assertAlmostEqual(car.wheel, 0.15, delta=0.01)   # 3 rad/s for 0.05 s
        while t < 1.0:
            car.step(t, 0.001)
            t += 0.001
        self.assertAlmostEqual(car.wheel, 0.3, delta=1e-9)

    def test_per_side_lock(self):
        car = Car((0, 0, 0), CarParams(steer_delay_s=0.0, steer_play=0.0))
        car.command(0.0, 0.0, -1.0)
        for i in range(1000):
            car.step(i * 0.001, 0.001)
        self.assertAlmostEqual(car.wheel, -0.315)
        car.command(1.0, 0.0, 1.0)
        for i in range(1000, 2000):
            car.step(i * 0.001, 0.001)
        self.assertAlmostEqual(car.wheel, 0.349)

    def test_play_band(self):
        car = Car((0, 0, 0), CarParams(steer_delay_s=0.0, steer_play=0.02))
        car.command(0.0, 0.0, 0.1)
        for i in range(1000):
            car.step(i * 0.001, 0.001)
        self.assertAlmostEqual(car.wheel, 0.09)     # servo 0.10, wheel lags by half the play
        car.command(1.0, 0.0, 0.095)                # inside the play: wheel does not move
        for i in range(1000, 2000):
            car.step(i * 0.001, 0.001)
        self.assertAlmostEqual(car.wheel, 0.09)

    def test_circle_radius(self):
        p = CarParams(steer_delay_s=0.0, steer_play=0.0)
        car = Car((0, 0, 0), p, v0=0.5)
        car.command(0.0, 0.5, 0.3)
        t, xs, ys = 0.0, [], []
        while t < 8.0:
            car.step(t, 0.001)
            t += 0.001
            xs.append(car.x)
            ys.append(car.y)
        R = p.wheelbase / math.tan(0.3)
        self.assertAlmostEqual(max(ys) - min(ys), 2 * R, delta=0.03)


class Scan(unittest.TestCase):
    def test_layout(self):
        self.assertEqual(N_BEAMS, 1440)
        self.assertAlmostEqual(ANGLE_MIN, -math.pi)
        self.assertAlmostEqual(math.degrees(ANGLE_INC), 0.25)

    def test_wall_ahead(self):
        segs = np.array([(2.0, -5.0, 2.0, 5.0)])
        r = raycast(segs, (0.0, 0.0, 0.0), lidar_x=0.215)
        self.assertAlmostEqual(r[N_BEAMS // 2], 2.0 - 0.215, places=6)    # beam 720 = 0 rad
        self.assertTrue(np.isinf(r[0]))                                     # behind, outside the FOV

    def test_no_walls_all_inf(self):
        r = raycast(np.zeros((0, 4)), (0.0, 0.0, 0.0))
        self.assertTrue(np.all(np.isinf(r)))

    def test_dropout_fraction(self):
        rng = np.random.default_rng(1)
        r = dropouts(np.ones(144000), 0.01, 4.0, rng)
        frac = np.mean(np.isinf(r))
        self.assertGreater(frac, 0.025)
        self.assertLess(frac, 0.05)
        self.assertTrue(np.all(dropouts(np.ones(10), 0.0, 4.0, rng) == 1.0))


class Geometry(unittest.TestCase):
    def test_body_clearance(self):
        p = CarParams()
        pts = np.array([[1.0, 0.0]])
        self.assertAlmostEqual(body_clearance(pts, (0, 0, 0), p), 1.0 - p.body_front)
        self.assertEqual(body_clearance(np.array([[0.1, 0.0]]), (0, 0, 0), p), 0.0)      # inside
        self.assertAlmostEqual(body_clearance(np.array([[0.1, 0.5]]), (0, 0, 0), p), 0.5 - p.body_half_width)
        self.assertEqual(body_clearance(np.zeros((0, 2)), (0, 0, 0), p), math.inf)

    def test_track_length_and_lane(self):
        c = rounded_rect()
        self.assertAlmostEqual(Progress(c).L, 23.0, delta=0.1)
        w = track_world(c, lane=1.1)
        cw, cb = w.clearance(start_pose(c))
        self.assertAlmostEqual(cw, 0.55 - CarParams().body_half_width, delta=0.01)
        self.assertEqual(cb, math.inf)

    def test_clockwise_right_turns(self):
        c = rounded_rect()
        d = np.diff(np.vstack([c, c[:1]]), axis=0)
        cross = d[:-1, 0] * d[1:, 1] - d[:-1, 1] * d[1:, 0]
        self.assertLess(cross.sum(), 0.0)           # turning right overall

    def test_popup_box_appears_late(self):
        w = corridor_world(lane=1.6, boxes=[Box(3.0, 0.0, appear_m=1.0)])
        self.assertEqual(w.update((0.0, 0.0, 0.0)), [])
        self.assertEqual(len(w.segments()), 4)
        front_at = 3.0 - 0.125 - 1.0                # car front 1.0 m before the box face
        self.assertEqual(len(w.update((front_at - CarParams().body_front + 0.01, 0.0, 0.0))), 1)
        self.assertEqual(len(w.segments()), 8)


class Loop(unittest.TestCase):
    def test_straight_into_box_is_contact(self):
        w = corridor_world(lane=1.6, boxes=[Box(3.0, 0.0)])
        r = run(StaticDriver(0.5), w, Car((0, 0, 0)), pass_guard, gate, lambda c: c.x > 5.0, t_max=20.0)
        self.assertEqual((r.outcome, r.reason), ('CONTACT', 'BOX'))

    def test_failed_guard_latches_and_stops_in_measured_distance(self):
        calls = []

        def guard(scan, v, d):
            calls.append(v)
            return dict(ready=len(calls) < 40, reason='MEASURED_OBSTACLE_IN_SWEPT_PATH')
        w = corridor_world(lane=1.6, length=30.0)
        car = Car((0, 0, 0), CarParams(), v0=0.0)
        r = run(StaticDriver(0.5), w, car, guard, gate, lambda c: False, t_max=20.0)
        self.assertEqual(r.outcome, 'GUARD_STOP')
        self.assertEqual(r.reason, 'MEASURED_OBSTACLE_IN_SWEPT_PATH')
        self.assertAlmostEqual(r.stop_v, 0.5, delta=1e-6)

    def test_mux_checks_zero_speed_commands_too(self):
        """As physical_drive_mux.py: a failed swept-path check latches STOP even when the driver asks for 0."""
        def guard(scan, v, d):
            return dict(ready=v > 0.0, reason='MEASURED_OBSTACLE_IN_SWEPT_PATH')
        w = corridor_world(lane=1.6, length=30.0)
        r = run(StaticDriver(0.0), w, Car((0, 0, 0)), guard, gate, lambda c: False, t_max=5.0)
        self.assertEqual((r.outcome, r.reason, r.mux_latched), ('GUARD_STOP', 'MEASURED_OBSTACLE_IN_SWEPT_PATH',
                                                                'MEASURED_OBSTACLE_IN_SWEPT_PATH'))

    def test_driver_latch_stops(self):
        w = corridor_world(lane=1.6, length=30.0)
        r = run(StaticDriver(0.5, t_latch=3.0), w, Car((0, 0, 0)), pass_guard, gate, lambda c: False, t_max=20.0)
        self.assertEqual((r.outcome, r.reason), ('DRIVER_STOP', 'DEAD_END'))

    def test_done(self):
        w = corridor_world(lane=1.6, length=30.0)
        r = run(StaticDriver(0.5), w, Car((0, 0, 0)), pass_guard, gate, lambda c: c.x > 2.0, t_max=20.0)
        self.assertEqual(r.outcome, 'DONE')
        self.assertAlmostEqual(r.min_wall_m, 0.8 - 0.155, delta=0.01)

    def test_steering_into_wall_is_contact(self):
        w = corridor_world(lane=1.1, length=30.0)
        r = run(StaticDriver(0.5, steer=0.3), w, Car((0, 0, 0)), pass_guard, gate, lambda c: False, t_max=20.0)
        self.assertEqual((r.outcome, r.reason), ('CONTACT', 'WALL'))


CAR = os.environ.get('F1TENTH_CAR_REPO')


@unittest.skipUnless(CAR and Path(CAR).expanduser().is_dir(), 'needs F1TENTH_CAR_REPO')
class TeamCode(unittest.TestCase):
    """The loop with the team's real driver and mux guard (the same code as on the car)."""

    @classmethod
    def setUpClass(cls):
        import car_copy_run
        Driver, guard, gate, _ = car_copy_run.team_code(CAR)
        cls.team = (Driver, guard, gate)   # tuple: plain functions as class attributes would become methods
        cls.ccr = car_copy_run

    def test_box_in_narrow_lane_never_touched(self):
        for mode in ('wall', 'ftg'):
            r = self.ccr.popup_run(*self.team, mode, 0.5, 1.0, 1.1, box_x=3.0)
            self.assertNotEqual(r.outcome, 'CONTACT', mode)

    def test_guard_stops_a_blind_driver(self):
        """A driver that ignores the box is stopped by the team mux guard before contact."""
        w = corridor_world(lane=1.6, length=30.0, boxes=[Box(3.0, 0.0)])
        r = run(StaticDriver(0.5), w, Car((0, 0, 0)), self.team[1], self.team[2], lambda c: False, t_max=20.0)
        self.assertEqual(r.outcome, 'GUARD_STOP')
        self.assertGreater(r.min_box_m, 0.0)


if __name__ == '__main__':
    unittest.main()
