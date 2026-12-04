#!/usr/bin/env python3
"""Offline tests for the local planner core (M5). No ROS required."""
import math
import pathlib
import sys
import unittest

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools/behavior"))
from frenet_core import _build, load_path, xy_to_sd  # noqa: E402
from frenet_core import sd_to_xy  # noqa: E402
from local_planner_core import (PlannerParams, collides, cost, feasible,  # noqa: E402
                                kappa_max_from_steer, make_candidates, min_shift_length,
                                path_curvature, plan, quintic_offset, relevant_obstacles,
                                select)

ROUTE = ROOT / "reference/generated/uj_technical_slam_01_registered.csv"


class QuinticOffsetTest(unittest.TestCase):
    def test_end_points(self):
        d, _, _ = quintic_offset(0.0, 0.5, 3.0, np.array([0.0, 3.0]))
        np.testing.assert_allclose(d, [0.0, 0.5])

    def test_flat_slope_and_curvature_at_ends(self):
        for s in (0.0, 3.0):
            _, d1, d2 = quintic_offset(0.0, 0.5, 3.0, s)
            self.assertAlmostEqual(float(d1), 0.0)
            self.assertAlmostEqual(float(d2), 0.0)
        _, d1, d2 = quintic_offset(0.0, 0.5, 3.0, np.array([1e-6, 3.0 - 1e-6]))
        np.testing.assert_allclose(d1, 0.0, atol=1e-9)
        np.testing.assert_allclose(d2, 0.0, atol=1e-5)

    def test_midpoint_is_halfway(self):
        d, d1, d2 = quintic_offset(-0.2, 0.6, 4.0, 2.0)
        self.assertAlmostEqual(float(d), 0.2)
        self.assertAlmostEqual(float(d1), 0.8 * 1.875 / 4.0)      # peak slope 15/8 * dd / L
        self.assertAlmostEqual(float(d2), 0.0)

    def test_monotonic_no_overshoot(self):
        s = np.linspace(0, 3, 301)
        d, _, _ = quintic_offset(0.1, -0.5, 3.0, s)
        self.assertTrue(np.all(np.diff(d) <= 1e-12))
        self.assertTrue(np.all((d >= -0.5 - 1e-12) & (d <= 0.1 + 1e-12)))

    def test_holds_outside(self):
        d, d1, d2 = quintic_offset(0.0, 0.5, 3.0, np.array([-1.0, 5.0]))
        np.testing.assert_allclose(d, [0.0, 0.5])
        np.testing.assert_allclose(d1, 0.0)
        np.testing.assert_allclose(d2, 0.0)

    def test_derivatives_match_numeric(self):
        s = np.linspace(0.1, 2.9, 50)
        h = 1e-5
        d, d1, d2 = quintic_offset(0.0, 0.5, 3.0, s)
        dp, _, _ = quintic_offset(0.0, 0.5, 3.0, s + h)
        dm, _, _ = quintic_offset(0.0, 0.5, 3.0, s - h)
        np.testing.assert_allclose(d1, (dp - dm) / (2 * h), atol=1e-6)
        np.testing.assert_allclose(d2, (dp - 2 * d + dm) / h**2, atol=1e-3)

    def test_peak_second_derivative(self):
        s = np.linspace(0, 3, 30001)
        _, _, d2 = quintic_offset(0.0, 0.5, 3.0, s)
        self.assertAlmostEqual(np.max(np.abs(d2)), 5.7735 * 0.5 / 9.0, places=4)

    def test_no_shift(self):
        d, d1, d2 = quintic_offset(0.3, 0.3, 2.0, np.linspace(0, 2, 11))
        np.testing.assert_allclose(d, 0.3)
        np.testing.assert_allclose(d1, 0.0)
        np.testing.assert_allclose(d2, 0.0)

    def test_bad_length_raises(self):
        with self.assertRaises(ValueError):
            quintic_offset(0, 0.5, 0.0, 1.0)


class MinShiftLengthTest(unittest.TestCase):
    def test_sprint_number(self):
        """delta 0.10 rad, wheelbase 0.33 m -> kappa 0.303 1/m; 0.5 m shift needs L >= ~3.1 m."""
        kappa = math.tan(0.10) / 0.33
        self.assertAlmostEqual(min_shift_length(0.5, kappa), 3.09, delta=0.01)

    def test_shift_at_that_length_is_feasible(self):
        kappa = math.tan(0.30) / 0.33
        L = min_shift_length(0.6, kappa)
        _, _, d2 = quintic_offset(0.0, 0.6, L, np.linspace(0, L, 20001))
        self.assertLessEqual(np.max(np.abs(d2)), kappa * (1 + 1e-4))

    def test_bad_kappa_raises(self):
        with self.assertRaises(ValueError):
            min_shift_length(0.5, 0.0)


class MakeCandidatesTest(unittest.TestCase):
    OFF = np.array([-0.4, 0.0, 0.4])

    def straight(self):
        x = np.linspace(0, 30, 301)
        return _build(x, np.zeros_like(x), np.ones_like(x), closed=False)

    def test_shapes_and_sampling(self):
        c = make_candidates(self.straight(), 2.0, 0.0, self.OFF, L=3.0, hold=1.0, ds=0.1)
        self.assertEqual(c["d"].shape, (3, 71))           # 7 m / 0.1 + 1
        self.assertEqual(c["x"].shape, (3, 71))
        self.assertAlmostEqual(c["s"][0], 2.0)
        self.assertAlmostEqual(c["s"][-1], 9.0)

    def test_profile_shift_hold_return(self):
        c = make_candidates(self.straight(), 0.0, 0.1, self.OFF, L=3.0, hold=1.0, ds=0.1)
        d = c["d"][2]                                     # target +0.4
        self.assertAlmostEqual(d[0], 0.1)                 # starts at the car's offset
        self.assertAlmostEqual(d[30], 0.4)                # end of shift
        self.assertAlmostEqual(d[40], 0.4)                # end of hold
        self.assertAlmostEqual(d[-1], 0.0)                # back on the line

    def test_world_points_on_straight(self):
        c = make_candidates(self.straight(), 5.0, 0.0, self.OFF, L=2.0, hold=0.0, ds=0.5)
        np.testing.assert_allclose(c["x"][:, 0], 5.0)
        np.testing.assert_allclose(c["y"], c["d"], atol=1e-9)   # straight along x: y = d

    def test_zero_candidate_stays_on_line(self):
        c = make_candidates(self.straight(), 0.0, 0.0, self.OFF, L=2.0, hold=1.0)
        np.testing.assert_allclose(c["d"][1], 0.0)

    def test_continuous_at_joins(self):
        """No jump in d, d' or d'' where shift, hold and return meet."""
        c = make_candidates(self.straight(), 0.0, 0.0, [0.5], L=3.0, hold=1.0, ds=0.01)
        # with ds = 0.01 m a continuous signal changes by at most (max slope) * ds per sample:
        # slope of d <= 0.31, of d1 <= 0.32, of d2 <= 60 * 0.5 / 27 = 1.11  -> step bounds below
        for key, tol in (("d", 0.004), ("d1", 0.004), ("d2", 0.012)):
            self.assertLess(np.max(np.abs(np.diff(c[key][0]))), tol, key)

    def test_on_team_route_offsets_hold(self):
        """On the real (curved, closed) route the world points really are at the planned offsets."""
        p = load_path(ROUTE)
        c = make_candidates(p, 30.0, 0.0, [-0.5, 0.5], L=2.5, hold=1.0, ds=0.1)   # wraps past 34.4 m
        s, d = xy_to_sd(p, c["x"].ravel(), c["y"].ravel())
        np.testing.assert_allclose(d, c["d"].ravel(), atol=1e-6)

    def test_bad_args_raise(self):
        for kw in (dict(L=0.0, hold=1.0), dict(L=2.0, hold=-1.0), dict(L=2.0, hold=1.0, ds=0.0),
                   dict(L=2.0, hold=1.0, L_back=0.0)):
            with self.assertRaises(ValueError):
                make_candidates(self.straight(), 0.0, 0.0, [0.3], **kw)


class CurvatureFeasibilityTest(unittest.TestCase):
    def straight(self):
        x = np.linspace(0, 30, 301)
        return _build(x, np.zeros_like(x), np.ones_like(x), closed=False)

    def test_kappa_max_from_steer(self):
        self.assertAlmostEqual(kappa_max_from_steer(0.10), 0.3040, places=4)
        self.assertAlmostEqual(kappa_max_from_steer(0.4189), math.tan(0.4189) / 0.33)
        for bad in (0.0, -0.1, math.pi / 2):
            with self.assertRaises(ValueError):
                kappa_max_from_steer(bad)

    def test_circle_curvature_and_sign(self):
        a = np.linspace(0, math.pi, 200)
        k_ccw = path_curvature(2 * np.cos(a), 2 * np.sin(a))       # left turn
        k_cw = path_curvature(2 * np.cos(-a), 2 * np.sin(-a))      # right turn
        np.testing.assert_allclose(k_ccw[2:-2], 0.5, rtol=1e-3)
        np.testing.assert_allclose(k_cw[2:-2], -0.5, rtol=1e-3)

    def test_straight_is_zero_and_spacing_independent(self):
        x = np.cumsum(np.r_[0, np.random.default_rng(1).uniform(0.05, 0.2, 50)])
        np.testing.assert_allclose(path_curvature(x, 0.5 * x), 0.0, atol=1e-12)

    def test_too_few_points_raises(self):
        with self.assertRaises(ValueError):
            path_curvature([0.0, 1.0], [0.0, 0.0])

    def test_shift_at_min_length_is_feasible_shorter_is_not(self):
        p = self.straight()
        kmax = kappa_max_from_steer(0.30)
        L = min_shift_length(0.5, kmax)
        ok, peak = feasible(make_candidates(p, 1.0, 0.0, [0.5], L * 1.05, 1.0, ds=0.02), kmax)
        self.assertTrue(ok[0])
        ok, peak = feasible(make_candidates(p, 1.0, 0.0, [0.5], L * 0.7, 1.0, ds=0.02), kmax)
        self.assertFalse(ok[0])
        self.assertGreater(peak[0], kmax)

    def test_bigger_offset_needs_more_curvature(self):
        c = make_candidates(self.straight(), 1.0, 0.0, [0.1, 0.3, 0.6], 2.0, 1.0)
        _, peak = feasible(c, 10.0)
        self.assertTrue(peak[0] < peak[1] < peak[2])

    def test_route_curvature_on_team_route(self):
        """Following the team route itself needs about 0.88 1/m (radius 1.1 m) at its sharpest point."""
        p = load_path(ROUTE)
        k = path_curvature(np.r_[p.x[-1], p.x, p.x[0]], np.r_[p.y[-1], p.y, p.y[0]])[1:-1]
        self.assertAlmostEqual(float(np.max(np.abs(k))), 0.88, delta=0.03)
        c = make_candidates(p, 30.0, 0.0, [0.0], 2.0, 1.0)
        ok, _ = feasible(c, kappa_max_from_steer(0.10))
        self.assertFalse(ok[0])                    # 0.10 rad cannot even follow the route here
        ok, _ = feasible(c, kappa_max_from_steer(0.4189))
        self.assertTrue(ok[0])

    def test_margin(self):
        c = make_candidates(self.straight(), 1.0, 0.0, [0.3], 3.0, 1.0)
        _, peak = feasible(c, 10.0)
        ok, _ = feasible(c, peak[0] * 1.01, margin=0.05)
        self.assertFalse(ok[0])
        with self.assertRaises(ValueError):
            feasible(c, 0.0)


class CollisionTest(unittest.TestCase):
    OFF = np.array([-0.5, 0.0, 0.5])

    def straight(self):
        x = np.linspace(0, 30, 301)
        return _build(x, np.zeros_like(x), np.ones_like(x), closed=False)

    def cands(self, p=None):
        return make_candidates(p or self.straight(), 0.0, 0.0, self.OFF, L=2.0, hold=1.5, ds=0.05)

    def test_box_on_the_line_blocks_only_the_middle(self):
        # box (r 0.125) at s = 2.7, d = 0 (in the hold section)
        hit, clr = collides(self.cands(), 2.7, 0.0, 0.125)
        self.assertEqual(hit.tolist(), [False, True, False])
        self.assertLess(clr[1], 0.0)                        # middle path drives through it
        self.assertAlmostEqual(clr[0], 0.5 - 0.125 - 0.155, delta=0.01)

    def test_box_on_the_left_blocks_left_and_centre(self):
        hit, _ = collides(self.cands(), 2.7, 0.3, 0.125)
        self.assertEqual(hit.tolist(), [False, True, True])

    def test_margin_matters(self):
        _, clr = collides(self.cands(), 2.7, 0.0, 0.125)
        hit_small, _ = collides(self.cands(), 2.7, 0.0, 0.125, margin=0.0)
        hit_big, _ = collides(self.cands(), 2.7, 0.0, 0.125, margin=clr[0] + 0.01)
        self.assertFalse(hit_small[0])
        self.assertTrue(hit_big[0])

    def test_no_obstacles(self):
        hit, clr = collides(self.cands(), [], [], [])
        self.assertFalse(hit.any())
        self.assertTrue(np.all(np.isinf(clr)))

    def test_several_obstacles_take_the_closest(self):
        _, clr1 = collides(self.cands(), [2.7], [0.0], [0.125])
        _, clr2 = collides(self.cands(), [2.7, 20.0], [0.0, 0.0], [0.125, 0.125])
        np.testing.assert_allclose(clr1, clr2)

    def test_obstacle_behind_or_far_ahead_ignored(self):
        hit, _ = collides(self.cands(), [-2.0, 15.0], [0.0, 0.0], [0.125, 0.125])
        self.assertFalse(hit.any())

    def test_on_team_route_in_a_corner(self):
        """Box built 0.4 m left of the curved route: the +0.5 candidate hits, -0.5 is clear."""
        p = load_path(ROUTE)
        c = make_candidates(p, 30.0, 0.0, self.OFF, L=2.0, hold=1.5, ds=0.05)
        bx, by = sd_to_xy(p, 32.7, 0.4)
        hit, _ = collides(c, float(bx), float(by), 0.125)
        self.assertTrue(hit[2])
        self.assertFalse(hit[0])

    def test_relevant_obstacles_drop_wall_pieces(self):
        """The two wall pieces seen in the N2 sim check (d = -0.78, -0.63) are outside the track."""
        m = relevant_obstacles([8.0, 23.73, 18.19], [0.35, -0.78, -0.63], 0.125, max_abs_d=0.6)
        self.assertEqual(m.tolist(), [True, False, False])


class CostSelectTest(unittest.TestCase):
    OFF = np.array([-0.4, 0.0, 0.4])

    def test_no_obstacle_prefers_line(self):
        c = cost(self.OFF, 0.0, np.inf)
        self.assertEqual(int(np.argmin(c)), 1)

    def test_keeps_previous_side(self):
        c = cost(self.OFF, 0.4, np.inf)                     # was on +0.4
        self.assertLess(c[2], c[0])                         # +0.4 cheaper than -0.4

    def test_more_room_is_cheaper(self):
        c = cost(np.array([-0.4, 0.4]), 0.0, np.array([0.05, 0.35]))
        self.assertLess(c[1], c[0])

    def test_select_skips_infeasible_and_hits(self):
        ok = np.array([True, True, False])
        hit = np.array([False, True, False])
        self.assertEqual(select(ok, hit, np.array([5.0, 0.0, -1.0])), 0)

    def test_select_none(self):
        self.assertIsNone(select([True, False], [True, False], [1.0, 2.0]))


class PlanTest(unittest.TestCase):
    P = load_path(ROUTE)

    def test_free_track_stays_on_line(self):
        for s0 in (2.0, 10.0, 20.0, 30.0):
            r = plan(self.P, s0, 0.0, 0.0, [], [], [])
            self.assertEqual(r.offset, 0.0)
            self.assertGreater(r.n_feasible, 0)

    def test_box_on_line_goes_around_with_margin(self):
        for s0 in (2.0, 10.0, 20.0, 30.0):
            r = plan(self.P, s0, 0.0, 0.0, [s0 + 3.0], [0.0], [0.125])
            self.assertGreaterEqual(abs(r.offset), 0.3, s0)
            ok_hit, clr = collides({"x": r.x[None], "y": r.y[None]},
                                   *[np.atleast_1d(v) for v in sd_to_xy(self.P, s0 + 3.0, 0.0)], 0.125)
            self.assertFalse(ok_hit[0])
            self.assertGreaterEqual(clr[0], 0.10)

    def test_box_on_the_left_goes_right(self):
        r = plan(self.P, 10.0, 0.0, 0.0, [13.0], [0.3], [0.125])
        self.assertLess(r.offset, 0.0)

    def test_wall_piece_ignored(self):
        r = plan(self.P, 10.0, 0.0, 0.0, [13.0], [-0.78], [0.125])
        self.assertEqual(r.offset, 0.0)

    def test_blocked_everywhere_returns_none(self):
        boxes_d = np.linspace(-0.6, 0.6, 9)
        r = plan(self.P, 10.0, 0.0, 0.0, np.full(9, 13.0), boxes_d, 0.125)
        self.assertEqual(r.index, -1)
        self.assertTrue(math.isnan(r.offset))

    def test_unsteerable_returns_none(self):
        r = plan(self.P, 30.0, 0.0, 0.0, [], [], [], PlannerParams(max_steer=0.10))
        self.assertEqual(r.index, -1)                       # 0.10 rad cannot follow the route here
        self.assertEqual(r.n_feasible, 0)

    def test_box_far_ahead_is_not_a_deadlock(self):
        """Box on the line 5-6 m ahead (car limits): a short hold returned every offset
        candidate to the line right at the box -> 'blocked' -> the car stopped for good
        (offline loop, 3 Dec). The offset must be held until past the box."""
        for s0 in (2.0, 10.0, 20.0, 29.0):
            for ahead in (5.0, 5.5):
                r = plan(self.P, s0, 0.0, 0.0, [(s0 + ahead) % self.P.length], [0.0], [0.125],
                         PlannerParams(max_steer=0.315, wheelbase=0.26))
                self.assertGreaterEqual(r.index, 0, f"s0={s0} ahead={ahead}")
                self.assertGreaterEqual(abs(r.offset), 0.3, f"s0={s0} ahead={ahead}")

    def test_inside_margin_beside_box_is_not_a_deadlock(self):
        """Car passing a box (box 0.2 m ahead of the rear axle), sideways only 0.05 m clear,
        i.e. inside the 0.10 m margin (tracking error): every path 'collided' -> stop beside
        the box (offline loop, 3 Dec). A path that keeps the sideways gap must be accepted."""
        from frenet_core import sd_to_xy
        for s0 in (5.0, 12.0, 20.0):
            sb, db, rb = s0 + 0.2, 0.0, 0.125
            d0 = -0.33                                   # 0.36 m from the box centre < 0.38
            r = plan(self.P, s0, d0, -0.45, [sb], [db], [rb])
            self.assertGreaterEqual(r.index, 0, f"s0={s0}")
            bx, by = sd_to_xy(self.P, sb, db)
            dist = np.hypot(r.x - bx, r.y - by)
            self.assertGreaterEqual(dist.min(), abs(d0 - db) - 0.011)   # keeps the sideways gap
            self.assertGreater(dist.min(), rb + 0.155)                  # never touches

    def test_box_close_ahead_keeps_full_margin(self):
        """Box 0.8 m ahead on the line: no relaxed margin (it is not beside the car)."""
        for s0 in (5.0, 12.0, 20.0):
            r = plan(self.P, s0, 0.0, 0.0, [s0 + 0.8], [0.0], [0.125])
            if r.index >= 0:
                from frenet_core import sd_to_xy
                bx, by = sd_to_xy(self.P, s0 + 0.8, 0.0)
                self.assertGreaterEqual(np.hypot(r.x - bx, r.y - by).min(), 0.125 + 0.155 + 0.10 - 1e-9)

    def test_box_behind_never_blocks(self):
        for s0 in (5.0, 12.0, 20.0):
            r = plan(self.P, s0, 0.0, 0.0, [s0 - 0.3], [0.1], [0.125])
            self.assertEqual(r.offset, 0.0, f"s0={s0}")

    def test_hold_reaches_past_the_box(self):
        """The chosen path keeps its offset until at least `hold` m past the box."""
        s0, sb = 10.0, 15.0
        r = plan(self.P, s0, 0.0, 0.0, [sb], [0.0], [0.125])
        at = np.abs(r.s - (sb + 0.125 + 0.5)) < 0.06
        self.assertTrue(at.any())
        self.assertAlmostEqual(float(r.d[at][0]), r.offset, places=6)

    def test_wheelbase_is_used(self):
        """Shorter wheelbase = tighter turns: at 0.315 rad the car (0.26 m) keeps at least
        as many candidates as the sim wheelbase (0.33 m), and strictly more somewhere."""
        more = False
        for s0 in (5.0, 15.0, 25.0, 30.0):
            a = plan(self.P, s0, 0.0, 0.0, [], [], [], PlannerParams(max_steer=0.315, wheelbase=0.33))
            b = plan(self.P, s0, 0.0, 0.0, [], [], [], PlannerParams(max_steer=0.315, wheelbase=0.26))
            self.assertGreaterEqual(b.n_feasible, a.n_feasible)
            more = more or b.n_feasible > a.n_feasible
        self.assertTrue(more)

    def test_result_path_starts_at_car(self):
        r = plan(self.P, 10.0, 0.2, 0.2, [], [], [])
        x0, y0 = sd_to_xy(self.P, 10.0, 0.2)
        self.assertAlmostEqual(float(r.x[0]), float(x0), places=9)
        self.assertAlmostEqual(float(r.y[0]), float(y0), places=9)


class ShiftUnderWayTest(unittest.TestCase):
    """Gym run R3a (3 Dec): re-planning every cycle with a FLAT start made the target slide
    ahead with the car; it never reached the offset and stopped blocked before the box."""

    def test_quintic_with_start_slope_meets_all_six_conditions(self):
        from local_planner_core import quintic_offset
        L, d0, d1, m = 2.5, 0.1, 0.45, 0.2
        d, d1s, d2s = quintic_offset(d0, d1, L, np.array([1e-9, L - 1e-9]), m)
        self.assertAlmostEqual(d[0], d0, places=6)
        self.assertAlmostEqual(d1s[0], m, places=6)
        self.assertAlmostEqual(d2s[0], 0.0, places=5)
        self.assertAlmostEqual(d[1], d1, places=6)
        self.assertAlmostEqual(d1s[1], 0.0, places=5)
        self.assertAlmostEqual(d2s[1], 0.0, places=5)

    def test_zero_slope_is_the_old_shift(self):
        from local_planner_core import quintic_offset
        u = np.linspace(0, 3, 31)
        np.testing.assert_allclose(quintic_offset(0.0, 0.4, 3.0, u)[0], quintic_offset(0.0, 0.4, 3.0, u, 0.0)[0])

    def test_derivatives_match_numeric_with_slope(self):
        from local_planner_core import quintic_offset
        s = np.linspace(0.05, 1.95, 39)
        h = 1e-6
        d, d1s, d2s = quintic_offset(-0.1, 0.3, 2.0, s, -0.15)
        dp = quintic_offset(-0.1, 0.3, 2.0, s + h, -0.15)[0]
        dm = quintic_offset(-0.1, 0.3, 2.0, s - h, -0.15)[0]
        np.testing.assert_allclose(d1s, (dp - dm) / (2 * h), atol=1e-6)
        H = 1e-4                                          # 2nd difference needs a larger step (rounding)
        dP = quintic_offset(-0.1, 0.3, 2.0, s + H, -0.15)[0]
        dM = quintic_offset(-0.1, 0.3, 2.0, s - H, -0.15)[0]
        np.testing.assert_allclose(d2s, (dP - 2 * d + dM) / H**2, atol=1e-4)

    def test_frenet_slope(self):
        from local_planner_core import frenet_slope
        P = load_path(ROUTE)
        for s0 in (3.0, 20.0):
            h = float(np.interp(s0, P.s, P.h))
            self.assertAlmostEqual(frenet_slope(P, s0, h), 0.0, places=2)
            self.assertAlmostEqual(frenet_slope(P, s0, h + math.radians(10)), math.tan(math.radians(10)), places=2)
            self.assertEqual(frenet_slope(P, s0, h + 1.5), 1.0)

    def drive(self, use_slope):
        """Straight 30 m route, replan every 0.05 s at 0.6 m/s toward a fixed target 0.45 m."""
        from follow_core import pure_pursuit
        from frenet_core import _build, xy_to_sd
        from local_planner_core import frenet_slope, make_candidates
        xs = np.linspace(0.0, 30.0, 301)
        P = _build(xs, np.zeros_like(xs), np.full(xs.size, np.nan), closed=False)
        x, y, yaw, ds = 0.0, 0.0, 0.0, []
        for _ in range(int(6.0 / 0.03)):                 # 6 m
            s0, d0 = xy_to_sd(P, x, y)
            m = frenet_slope(P, s0, yaw) if use_slope else 0.0
            c = make_candidates(P, s0, d0, [0.45], 2.0, 3.0, 0.1, slope0=m)
            steer, _ = pure_pursuit(x, y, yaw, c["x"][0], c["y"][0], 0.8, 0.33, 0.4189)
            x += 0.6 * math.cos(yaw) * 0.05
            y += 0.6 * math.sin(yaw) * 0.05
            yaw += 0.6 / 0.33 * math.tan(steer) * 0.05
            ds.append((x, y))
        return np.array(ds)

    def test_replanned_shift_reaches_the_offset(self):
        tr = self.drive(use_slope=True)
        self.assertGreater(tr[tr[:, 0] > 4.0, 1].min(), 0.40)   # within 5 cm of 0.45 by 4 m

    def test_flat_restart_does_not_reach_it_documents_the_bug(self):
        bad, good = self.drive(False), self.drive(True)
        self.assertLess(bad[bad[:, 0] > 2.5, 1].min(), good[good[:, 0] > 2.5, 1].min())


if __name__ == "__main__":
    unittest.main()
