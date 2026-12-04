#!/usr/bin/env python3
"""Offline tests for path following (N3: F17-F19). No ROS required."""
import math
import pathlib
import sys
import unittest

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools/behavior"))
from follow_core import (EMPTY_MEMORY, confirm_obstacles, pure_pursuit,  # noqa: E402
                         remember_obstacles, speed_command, stitch_start)

L = 0.33          # sim wheelbase
MAX = 0.4189


def line(y0=0.0, n=101, length=10.0):
    x = np.linspace(0.0, length, n)
    return x, np.full(n, y0)


def simulate(path_x, path_y, x, y, yaw, ld=0.8, v=1.0, dt=0.02, steps=600, wb=L, max_steer=MAX):
    """Kinematic bicycle at the rear axle, steered by pure_pursuit."""
    trace = []
    for _ in range(steps):
        steer, _ = pure_pursuit(x, y, yaw, path_x, path_y, ld, wb, max_steer)
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw += v / wb * math.tan(steer) * dt
        trace.append((x, y, yaw, steer))
    return np.array(trace)


class PurePursuitTest(unittest.TestCase):
    def test_on_line_goes_straight(self):
        px, py = line()
        steer, i = pure_pursuit(0.0, 0.0, 0.0, px, py, 0.8, L, MAX)
        self.assertAlmostEqual(steer, 0.0, places=12)
        self.assertAlmostEqual(px[i], 0.8, places=9)

    def test_line_to_the_left_steers_left_and_right_steers_right(self):
        px, py = line(0.3)
        self.assertGreater(pure_pursuit(0.0, 0.0, 0.0, px, py, 0.8, L, MAX)[0], 0.0)
        px, py = line(-0.3)
        self.assertLess(pure_pursuit(0.0, 0.0, 0.0, px, py, 0.8, L, MAX)[0], 0.0)

    def test_formula_value(self):
        """Target at (0.8, 0.3) exactly: steer = atan(L * 2*0.3 / (0.8^2+0.3^2))."""
        px, py = np.array([0.8, 2.0]), np.array([0.3, 0.3])
        steer, i = pure_pursuit(0.0, 0.0, 0.0, px, py, 0.8, L, MAX)
        self.assertEqual(i, 0)
        self.assertAlmostEqual(steer, math.atan(L * 0.6 / 0.73), places=12)

    def test_circle_needs_its_curvature(self):
        """On a circle of radius R the steady steering is atan(L/R) (pure pursuit is exact on arcs)."""
        R = 3.0
        t = np.linspace(-0.5, 2.0, 600)
        px, py = R * np.sin(t), R - R * np.cos(t)       # starts at (0,0) heading +x, turns left
        steer, _ = pure_pursuit(0.0, 0.0, 0.0, px, py, 0.8, L, MAX)
        self.assertAlmostEqual(steer, math.atan(L / R), places=3)

    def test_yaw_is_used(self):
        """Car heading 90 deg left of a straight path along +x: must steer right, hard."""
        px, py = line()
        steer, _ = pure_pursuit(1.0, 0.0, math.pi / 2, px, py, 0.8, L, MAX)
        self.assertEqual(steer, -MAX)

    def test_clamped(self):
        px, py = np.array([0.1, 0.2]), np.array([0.8, 1.6])
        self.assertEqual(pure_pursuit(0.0, 0.0, 0.0, px, py, 0.5, L, 0.315)[0], 0.315)

    def test_points_behind_nearest_are_skipped(self):
        """Path starting behind the car: target is ahead of the nearest point, not behind."""
        px, py = np.linspace(-5.0, 5.0, 201), np.zeros(201)
        _, i = pure_pursuit(0.0, 0.0, 0.0, px, py, 0.8, L, MAX)
        self.assertAlmostEqual(px[i], 0.8, places=9)

    def test_short_path_uses_last_point(self):
        px, py = np.array([0.0, 0.2, 0.4]), np.zeros(3)
        steer, i = pure_pursuit(0.0, 0.0, 0.0, px, py, 0.8, L, MAX)
        self.assertEqual((steer, i), (0.0, 2))

    def test_empty_and_degenerate(self):
        self.assertEqual(pure_pursuit(0.0, 0.0, 0.0, [], [], 0.8, L, MAX), (0.0, -1))
        self.assertEqual(pure_pursuit(1.0, 1.0, 0.0, [1.0], [1.0], 0.8, L, MAX), (0.0, 0))

    def test_bad_params_raise(self):
        px, py = line()
        for bad in ((0.0, L, MAX), (0.8, 0.0, MAX), (0.8, L, 0.0)):
            with self.assertRaises(ValueError):
                pure_pursuit(0.0, 0.0, 0.0, px, py, *bad)

    def test_closed_loop_converges_to_line(self):
        """Start 0.4 m right of the line, 10 deg off: within 4 m the car is on the line (< 3 cm)."""
        px, py = line(0.0, 2001, 20.0)
        tr = simulate(px, py, 0.0, -0.4, math.radians(10), steps=300)    # 6 m at 1 m/s
        after = tr[tr[:, 0] > 4.0]
        self.assertLess(np.abs(after[:, 1]).max(), 0.03)
        self.assertLessEqual(np.abs(tr[:, 3]).max(), MAX)

    def test_closed_loop_follows_quintic_shift(self):
        """Path = 0.45 m quintic shift over 3 m (an avoidance): tracking error stays < 0.10 m."""
        s = np.linspace(0.0, 12.0, 1201)
        u = np.clip((s - 2.0) / 3.0, 0.0, 1.0)
        d = 0.45 * (10 * u**3 - 15 * u**4 + 6 * u**5)
        tr = simulate(s, d, 0.0, 0.0, 0.0, steps=500)                    # 10 m
        err = np.abs(tr[:, 1] - np.interp(tr[:, 0], s, d))
        self.assertLess(err.max(), 0.10)

    def test_car_wheelbase_and_limit(self):
        """Car values (wheelbase 0.26, 0.315 rad): converges on a 2 m circle (needs atan(0.26/2) = 0.129 rad)."""
        R = 2.0
        t = np.linspace(0.0, 2 * math.pi, 1500)
        px, py = R * np.sin(t), R - R * np.cos(t)
        tr = simulate(px, py, 0.0, 0.0, 0.0, wb=0.26, max_steer=0.315, v=0.3, steps=1500)
        r = np.hypot(tr[200:, 0], tr[200:, 1] - R)
        self.assertLess(np.abs(r - R).max(), 0.05)


class ConfirmTest(unittest.TestCase):
    def test_same_place_confirmed_new_place_not(self):
        m = confirm_obstacles([1.0, 5.0], [0.0, 0.0], [1.05, 3.0], [0.02, 0.0], 0.3)
        np.testing.assert_array_equal(m, [True, False])

    def test_tol_is_inclusive(self):
        self.assertTrue(confirm_obstacles([0.0], [0.0], [0.3], [0.0], 0.3)[0])
        self.assertFalse(confirm_obstacles([0.0], [0.0], [0.31], [0.0], 0.3)[0])

    def test_empty_inputs(self):
        self.assertEqual(confirm_obstacles([], [], [1.0], [1.0], 0.3).tolist(), [False])
        self.assertEqual(confirm_obstacles([1.0], [1.0], [], [], 0.3).size, 0)


class MemoryTest(unittest.TestCase):
    def test_new_obstacle_is_added(self):
        m = remember_obstacles(EMPTY_MEMORY, [1.0], [2.0], [0.12], 5.0, 2.0, 0.3)
        self.assertEqual([a.tolist() for a in m], [[1.0], [2.0], [0.12], [5.0]])

    def test_dropped_detection_kept_for_keep_seconds(self):
        m = remember_obstacles(EMPTY_MEMORY, [1.0], [2.0], [0.12], 0.0, 2.0, 0.3)
        m = remember_obstacles(m, [], [], [], 1.5, 2.0, 0.3)       # detector lost it
        self.assertEqual(m[0].tolist(), [1.0])
        m = remember_obstacles(m, [], [], [], 2.0, 2.0, 0.3)       # exactly keep: still kept
        self.assertEqual(m[0].size, 1)
        m = remember_obstacles(m, [], [], [], 2.01, 2.0, 0.3)      # older than keep: gone
        self.assertEqual(m[0].size, 0)

    def test_seen_again_refreshes_not_duplicates(self):
        m = remember_obstacles(EMPTY_MEMORY, [1.0], [2.0], [0.12], 0.0, 2.0, 0.3)
        m = remember_obstacles(m, [1.1], [2.05], [0.13], 1.9, 2.0, 0.3)
        self.assertEqual(m[0].tolist(), [1.1])
        self.assertEqual(m[3].tolist(), [1.9])
        m = remember_obstacles(m, [], [], [], 3.5, 2.0, 0.3)       # 1.6 s after refresh: kept
        self.assertEqual(m[0].size, 1)

    def test_two_boxes_one_dropped(self):
        m = remember_obstacles(EMPTY_MEMORY, [1.0, 5.0], [0.0, 0.0], [0.1, 0.1], 0.0, 2.0, 0.3)
        m = remember_obstacles(m, [5.02], [0.0], [0.1], 0.5, 2.0, 0.3)
        self.assertEqual(sorted(m[0].tolist()), [1.0, 5.02])


class StitchTest(unittest.TestCase):
    PS = np.linspace(10.0, 16.0, 61)
    PD = 0.3 * np.clip((PS - 10.0) / 2.0, 0, 1)          # ramp 0 -> 0.3 over 2 m, then hold

    def test_close_to_plan_starts_on_plan(self):
        d, m, used = stitch_start(self.PS, self.PD, 11.0, 0.10, 0.0, 100.0, False, 0.2)
        self.assertTrue(used)
        self.assertAlmostEqual(d, 0.15, places=6)              # plan d at s=11, not the car's 0.10
        self.assertAlmostEqual(m, 0.15, places=2)              # plan slope 0.3/2

    def test_far_from_plan_starts_at_car(self):
        self.assertEqual(stitch_start(self.PS, self.PD, 11.0, 0.40, 0.05, 100.0, False, 0.2),
                         (0.40, 0.05, False))

    def test_outside_plan_or_no_plan_starts_at_car(self):
        self.assertFalse(stitch_start(self.PS, self.PD, 17.0, 0.3, 0.0, 100.0, False, 0.2)[2])
        self.assertFalse(stitch_start(self.PS, self.PD, 9.0, 0.0, 0.0, 100.0, False, 0.2)[2])
        self.assertFalse(stitch_start([], [], 9.0, 0.0, 0.0, 100.0, False, 0.2)[2])

    def test_closed_route_wraps(self):
        ps = np.linspace(34.0, 38.0, 41)                       # plan crosses the lap line (L = 35.3)
        pd = np.full(ps.size, 0.3)
        d, _, used = stitch_start(ps, pd, 1.0, 0.25, 0.0, 35.3, True, 0.2)   # s0 = 1.0 = 36.3 unwrapped
        self.assertTrue(used)
        self.assertAlmostEqual(d, 0.3)

    def test_lagging_car_still_reaches_the_offset(self):
        """Car with a steering bias pulling it 4 cm/m off its path (like the Gym in a corner):
        re-planning from the car never reaches 0.45; stitched plans do (car within 0.1 m)."""
        from frenet_core import _build, xy_to_sd
        from local_planner_core import frenet_slope, make_candidates
        xs = np.linspace(0.0, 40.0, 401)
        P = _build(xs, np.zeros_like(xs), np.full(xs.size, np.nan), closed=False)

        def drive(stitch, bias=0.06):
            x, y, yaw, prev, out = 0.0, 0.0, 0.0, (np.zeros(0), np.zeros(0)), []
            for _ in range(200):                                # 6 m at 0.6 m/s
                s0, d0 = xy_to_sd(P, x, y)
                d_st, m, _ = (stitch_start(*prev, s0, d0, frenet_slope(P, s0, yaw), P.length, False, 0.2)
                              if stitch else (d0, frenet_slope(P, s0, yaw), False))
                c = make_candidates(P, s0, d_st, [0.45], 2.0, 3.0, 0.1, slope0=m)
                prev = (c["s"], c["d"][0])
                steer, _ = pure_pursuit(x, y, yaw, c["x"][0], c["y"][0], 0.8, 0.33, 0.4189)
                steer -= bias                                   # actuator bias: the car lags right
                x += 0.6 * math.cos(yaw) * 0.05
                y += 0.6 * math.sin(yaw) * 0.05
                yaw += 0.6 / 0.33 * math.tan(steer) * 0.05
                out.append((x, y))
            return np.array(out)
        bad, good = drive(False), drive(True)
        self.assertLess(bad[bad[:, 0] > 4.0, 1].max(), 0.30)   # the Gym symptom: stuck well short
        self.assertGreater(good[good[:, 0] > 4.0, 1].max(), 0.42)
        ok = drive(True, bias=0.0)                              # no bias: small overshoot only
        self.assertLess(ok[ok[:, 0] > 4.0, 1].max(), 0.52)
        self.assertGreater(ok[ok[:, 0] > 4.0, 1].min(), 0.44)


class SpeedTest(unittest.TestCase):
    def test_route_speed_capped(self):
        self.assertEqual(speed_command(2.5, 1.0, False, 0.6), 1.0)
        self.assertEqual(speed_command(0.7, 1.0, False, 0.6), 0.7)

    def test_no_route_speed_uses_cap(self):
        for v in (float("nan"), None, 0.0, -1.0):
            self.assertEqual(speed_command(v, 1.0, False, 0.6), 1.0)

    def test_avoiding_slower(self):
        self.assertEqual(speed_command(2.5, 1.0, True, 0.6), 0.6)
        self.assertEqual(speed_command(0.4, 1.0, True, 0.6), 0.4)

    def test_bad_raise(self):
        with self.assertRaises(ValueError):
            speed_command(1.0, -1.0, False, 0.6)


class LocalPlannerParamFileTest(unittest.TestCase):
    """The node reads these YAMLs; check the car file keeps the car's safety values."""

    def load(self, name):
        import yaml
        return yaml.safe_load((ROOT / "config/behavior" / name).read_text())["local_planner"]["ros__parameters"]

    def test_same_keys_in_both(self):
        self.assertEqual(set(self.load("local_planner_sim.yaml")), set(self.load("local_planner_car.yaml")))

    def test_car_safety_values(self):
        p = self.load("local_planner_car.yaml")
        self.assertEqual(p["drive_topic"], "/drive_shadow")
        self.assertLessEqual(p["v_max"], 0.3)
        self.assertLessEqual(p["v_avoid"], p["v_max"])
        self.assertLessEqual(p["max_steer"], 0.315)
        self.assertEqual(p["wheelbase"], 0.26)
        self.assertEqual(p["base_frame"], "base_link")

    def test_floats_are_floats(self):
        for name in ("local_planner_sim.yaml", "local_planner_car.yaml"):
            p = self.load(name)
            for k in ("rate_hz", "lookahead", "wheelbase", "max_steer", "v_max", "v_avoid", "margin", "hold"):
                self.assertIsInstance(p[k], float, f"{name}: {k}")

    def test_obstacles_inflated(self):
        """R3a: the detector circle misses box corners (passed 3-4 cm from a box planned at
        10 cm). Both files must inflate detected boxes by at least 5 cm."""
        for name in ("local_planner_sim.yaml", "local_planner_car.yaml"):
            self.assertGreaterEqual(self.load(name)["obstacle_inflate"], 0.05, name)

    def test_route_file_exists(self):
        for name in ("local_planner_sim.yaml", "local_planner_car.yaml"):
            self.assertTrue((ROOT / self.load(name)["path_file"]).exists(), name)


if __name__ == "__main__":
    unittest.main()
