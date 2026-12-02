#!/usr/bin/env python3
"""Offline tests for the Frenet frame (M4, F7-F9). No ROS required."""
import math
import pathlib
import sys
import tempfile
import unittest

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools/behavior"))
from frenet_core import (_build, load_path, sd_to_xy, transform_2d,  # noqa: E402
                         xy_to_sd, yaw_from_quaternion)

ROUTE = ROOT / "reference/generated/uj_technical_slam_01_registered.csv"
SPEED = ROOT / "reference/generated/uj_technical_slam_01_speed_profile.csv"
CENTER = ROOT / "maps/uj_technical_loop_v1_centerline.csv"


def straight():
    x = np.linspace(0.0, 10.0, 101)
    return _build(x, np.zeros_like(x), np.ones_like(x), closed=False)


def circle(r=2.0, n=200):          # counter-clockwise
    a = np.linspace(0, 2 * np.pi, n, endpoint=False)
    return _build(r * np.cos(a), r * np.sin(a), np.ones(n))


def ds(a, b, L):                   # signed s difference on a loop
    return (a - b + L / 2) % L - L / 2


class LoadPathTest(unittest.TestCase):
    def test_team_route(self):
        p = load_path(ROUTE)
        self.assertEqual(p.x.size, 344)
        self.assertTrue(p.closed)
        self.assertAlmostEqual(p.length, 34.375, places=2)
        self.assertEqual(p.s[0], 0.0)
        self.assertTrue(np.all(np.diff(p.s) > 0))
        self.assertTrue(0.9 <= p.speed.min() and p.speed.max() <= 1.2)

    def test_speed_profile_replaces_speed(self):
        p = load_path(ROUTE, SPEED)
        self.assertEqual(p.speed.size, 344)
        self.assertAlmostEqual(p.speed[0], 0.995, places=3)

    def test_speed_profile_wrong_length_raises(self):
        with tempfile.NamedTemporaryFile("w", suffix=".csv", delete=False) as f:
            f.write("index,planned_speed_mps\n0,1.0\n1,1.0\n")
        with self.assertRaises(ValueError):
            load_path(ROUTE, f.name)

    def test_centerline_csv(self):
        p = load_path(CENTER)
        self.assertTrue(p.closed)
        self.assertAlmostEqual(p.length, 35.3, delta=0.1)
        self.assertTrue(np.all(np.isnan(p.speed)))

    def test_missing_file_raises(self):
        with self.assertRaises(FileNotFoundError):
            load_path(ROOT / "no_such_file.csv")

    def test_open_vs_closed_detection(self):
        self.assertFalse(straight().closed)
        self.assertTrue(circle().closed)


class FrenetStraightTest(unittest.TestCase):
    P = straight()

    def test_left_is_positive(self):
        self.assertEqual(tuple(round(v, 9) for v in xy_to_sd(self.P, 2.0, 0.5)), (2.0, 0.5))
        self.assertEqual(tuple(round(v, 9) for v in xy_to_sd(self.P, 2.0, -0.5)), (2.0, -0.5))

    def test_sd_to_xy(self):
        x, y = sd_to_xy(self.P, 3.0, -0.25)
        self.assertAlmostEqual(float(x), 3.0)
        self.assertAlmostEqual(float(y), -0.25)

    def test_beyond_ends_clipped(self):
        s, _ = xy_to_sd(self.P, 12.0, 0.0)
        self.assertAlmostEqual(s, 10.0)
        s, _ = xy_to_sd(self.P, -3.0, 0.0)
        self.assertAlmostEqual(s, 0.0)

    def test_arrays_keep_shape(self):
        s, d = xy_to_sd(self.P, np.array([1.0, 2.0, 3.0]), np.array([0.1, 0.0, -0.1]))
        self.assertEqual(s.shape, (3,))
        np.testing.assert_allclose(d, [0.1, 0.0, -0.1], atol=1e-9)


class FrenetCircleTest(unittest.TestCase):
    P = circle(2.0)

    def test_inside_is_left_for_ccw(self):
        _, d = xy_to_sd(self.P, 1.7, 0.0)       # 0.3 m inside the circle
        self.assertAlmostEqual(d, 0.3, delta=0.002)
        _, d = xy_to_sd(self.P, 2.3, 0.0)       # outside -> right -> negative
        self.assertAlmostEqual(d, -0.3, delta=0.002)

    def test_s_wraps(self):
        x1, y1 = sd_to_xy(self.P, 1.0, 0.2)
        x2, y2 = sd_to_xy(self.P, 1.0 + self.P.length, 0.2)
        self.assertAlmostEqual(float(x1), float(x2), places=9)
        self.assertAlmostEqual(float(y1), float(y2), places=9)

    def test_round_trip_near_start_line(self):
        s = np.array([0.0, 0.01, self.P.length - 0.01])
        d = np.array([0.3, -0.3, 0.1])
        s2, d2 = xy_to_sd(self.P, *sd_to_xy(self.P, s, d))
        np.testing.assert_allclose(ds(s2, s, self.P.length), 0.0, atol=1e-6)
        np.testing.assert_allclose(d2, d, atol=1e-6)


class FrenetTeamRouteTest(unittest.TestCase):
    P = load_path(ROUTE)

    def test_waypoints_have_d_zero(self):
        s, d = xy_to_sd(self.P, self.P.x, self.P.y)
        np.testing.assert_allclose(d, 0.0, atol=1e-6)
        np.testing.assert_allclose(ds(s, self.P.s, self.P.length), 0.0, atol=1e-6)

    def test_round_trip_under_1cm(self):
        """Requirement F9: xy -> (s, d) -> xy error < 1 cm for |d| <= 0.6 m, all around the loop."""
        rng = np.random.default_rng(0)
        s = rng.uniform(0, self.P.length, 2000)
        d = rng.uniform(-0.6, 0.6, 2000)
        x, y = sd_to_xy(self.P, s, d)
        s2, d2 = xy_to_sd(self.P, x, y)
        x2, y2 = sd_to_xy(self.P, s2, d2)
        self.assertLess(np.max(np.hypot(x2 - x, y2 - y)), 0.01)
        self.assertLess(np.max(np.abs(d2 - d)), 0.01)
        self.assertLess(np.max(np.abs(ds(s2, s, self.P.length))), 0.01)

    def test_offset_point_is_d_away(self):
        """A point built 0.4 m left of the route is 0.4 m from the route centre point."""
        x, y = sd_to_xy(self.P, 10.0, 0.4)
        cx, cy = sd_to_xy(self.P, 10.0, 0.0)
        self.assertAlmostEqual(math.hypot(float(x - cx), float(y - cy)), 0.4, places=9)


class TransformTest(unittest.TestCase):
    def test_identity(self):
        self.assertEqual(tuple(float(v) for v in transform_2d(1.0, 2.0, 0, 0, 0)), (1.0, 2.0))

    def test_rotate_90_and_shift(self):
        x, y = transform_2d(1.0, 0.0, 5.0, -1.0, math.pi / 2)   # point ahead of a car facing +y
        self.assertAlmostEqual(float(x), 5.0)
        self.assertAlmostEqual(float(y), 0.0)

    def test_yaw_from_quaternion(self):
        for yaw in (0.0, 0.7, -2.5, math.pi - 1e-6):
            q = (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
            self.assertAlmostEqual(yaw_from_quaternion(*q), yaw, places=6)


if __name__ == "__main__":
    unittest.main()
