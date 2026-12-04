#!/usr/bin/env python3
"""Offline tests for Follow-the-Gap core (M3). No ROS required."""
import math
import pathlib
import sys
import unittest

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools/behavior"))
from ftg_core import (FtgParams, aim_index, apply_bubble, extend_disparities,  # noqa: E402
                      ftg_step, max_gap, preprocess, speed_rule, steer_from_index)

INC = math.radians(0.25)          # LakiBeam-like spacing
ANGLE_MIN = math.radians(-135.0)  # 270 deg scan, 1081 beams
N = 1081


class PreprocessTest(unittest.TestCase):
    def test_front_fov_only(self):
        r, i0 = preprocess(np.full(N, 5.0), ANGLE_MIN, INC, 180.0, 10.0)
        self.assertEqual(r.size, 721)          # -90..+90 deg at 0.25 deg
        self.assertAlmostEqual(ANGLE_MIN + i0 * INC, math.radians(-90.0), places=6)

    def test_bad_beams(self):
        raw = np.array([np.inf, np.nan, -1.0, 0.0, 3.0, 50.0])
        r, i0 = preprocess(raw, -0.01, 0.004, 360.0, 10.0)
        np.testing.assert_allclose(r, [10.0, 0.0, 0.0, 0.0, 3.0, 10.0])
        self.assertEqual(i0, 0)

    def test_all_inf_is_all_free(self):
        r, _ = preprocess(np.full(N, np.inf), ANGLE_MIN, INC, 180.0, 8.0)
        self.assertTrue(np.all(r == 8.0))

    def test_all_inf_blocked_when_no_return_not_free(self):
        r, _ = preprocess(np.full(N, np.inf), ANGLE_MIN, INC, 180.0, 8.0, no_return_free=False)
        self.assertTrue(np.all(r == 0.0))

    def test_smoothing_keeps_blocked_zero_and_makes_no_fake_near_point(self):
        """Valid 3 m beams next to blocked ones: after smoothing the blocked beams are
        exactly 0 and every valid beam is still 3 m (a plain average gave ~0.6-2.4 m)."""
        raw = np.full(N, 3.0)
        raw[500:540] = np.inf
        r, i0 = preprocess(raw, ANGLE_MIN, INC, 180.0, 8.0, smooth_n=5, no_return_free=False)
        blocked = np.zeros(N, bool)
        blocked[500:540] = True
        blocked = blocked[i0:i0 + r.size]
        self.assertTrue(np.all(r[blocked] == 0.0))
        self.assertTrue(np.allclose(r[~blocked], 3.0))

    def test_all_nan_is_all_blocked(self):
        r, _ = preprocess(np.full(N, np.nan), ANGLE_MIN, INC, 180.0, 8.0, smooth_n=5)
        self.assertTrue(np.all(r == 0.0))

    def test_empty_and_bad_inc(self):
        self.assertEqual(preprocess([], ANGLE_MIN, INC, 180.0, 8.0)[0].size, 0)
        self.assertEqual(preprocess([1.0, 2.0], ANGLE_MIN, 0.0, 180.0, 8.0)[0].size, 0)

    def test_fov_outside_scan(self):
        # scan only covers +100..+110 deg, front FOV 90 deg -> nothing kept
        r, _ = preprocess(np.ones(41), math.radians(100), INC, 90.0, 8.0)
        self.assertEqual(r.size, 0)

    def test_one_beam(self):
        r, i0 = preprocess([2.0], 0.0, INC, 90.0, 8.0, smooth_n=5)
        np.testing.assert_allclose(r, [2.0])
        self.assertEqual(i0, 0)

    def test_smoothing_keeps_length_and_constant(self):
        r, _ = preprocess(np.full(N, 4.0), ANGLE_MIN, INC, 180.0, 8.0, smooth_n=4)  # -> 5
        self.assertEqual(r.size, 721)
        np.testing.assert_allclose(r, 4.0)

    def test_smoothing_averages_spike(self):
        raw = np.array([1.0, 1.0, 4.0, 1.0, 1.0])
        r, _ = preprocess(raw, 0.0, 0.01, 360.0, 8.0, smooth_n=3)
        np.testing.assert_allclose(r, [1.0, 2.0, 2.0, 2.0, 1.0])

    def test_input_not_modified(self):
        raw = np.array([np.inf, 1.0, np.nan])
        preprocess(raw, 0.0, 0.01, 360.0, 8.0)
        self.assertTrue(np.isinf(raw[0]) and np.isnan(raw[2]))


class BubbleTest(unittest.TestCase):
    def test_width_matches_formula(self):
        r = np.full(721, 5.0)
        r[360] = 1.0
        out = apply_bubble(r, INC, 0.2)
        half = math.ceil(math.atan2(0.2, 1.0) / INC)       # 46 beams
        zeros = np.flatnonzero(out == 0.0)
        self.assertEqual(zeros[0], 360 - half)
        self.assertEqual(zeros[-1], 360 + half)

    def test_farther_point_smaller_bubble(self):
        r = np.full(721, 9.0)
        r[360] = 3.0
        near = np.full(721, 9.0)
        near[360] = 1.0
        self.assertLess((apply_bubble(r, INC, 0.2) == 0).sum(),
                        (apply_bubble(near, INC, 0.2) == 0).sum())

    def test_ignores_existing_zeros(self):
        r = np.array([0.0, 0.0, 5.0, 5.0, 2.0, 5.0, 5.0, 5.0])
        out = apply_bubble(r, 0.05, 0.05)        # half = ceil(atan(0.025)/0.05) = 1
        np.testing.assert_allclose(out, [0, 0, 5, 0, 0, 0, 5, 5])

    def test_edge_closest_clipped(self):
        r = np.full(200, 5.0)
        r[0] = 0.5
        out = apply_bubble(r, INC, 0.2)          # half = ceil(atan(0.4)/INC) = 88
        np.testing.assert_allclose(out[:89], 0.0)
        np.testing.assert_allclose(out[89:], 5.0)

    def test_very_close_blocks_everything(self):
        r = np.full(100, 5.0)
        r[50] = 0.01
        out = apply_bubble(r, INC, 0.2)          # atan(20) ~ 87 deg >> 25 deg of beams
        self.assertTrue(np.all(out == 0.0))

    def test_all_zero_and_empty(self):
        np.testing.assert_allclose(apply_bubble(np.zeros(5), INC, 0.2), 0.0)
        self.assertEqual(apply_bubble(np.zeros(0), INC, 0.2).size, 0)

    def test_input_not_modified(self):
        r = np.array([5.0, 1.0, 5.0])
        apply_bubble(r, INC, 0.2)
        np.testing.assert_allclose(r, [5.0, 1.0, 5.0])


class DisparityTest(unittest.TestCase):
    def test_edge_extended_to_far_side_higher_index(self):
        r = np.array([1.0] * 5 + [5.0] * 300)
        out = extend_disparities(r, INC, 0.25, 0.3)
        n = math.ceil(math.atan2(0.25, 1.0) / INC)          # 57 beams at 1 m
        np.testing.assert_allclose(out[5:5 + n], 1.0)
        np.testing.assert_allclose(out[5 + n:], 5.0)

    def test_edge_extended_to_far_side_lower_index(self):
        r = np.array([5.0] * 300 + [1.0] * 5)
        out = extend_disparities(r, INC, 0.25, 0.3)
        n = math.ceil(math.atan2(0.25, 1.0) / INC)
        np.testing.assert_allclose(out[300 - n:300], 1.0)
        np.testing.assert_allclose(out[:300 - n], 5.0)

    def test_small_steps_untouched(self):
        r = np.linspace(1.0, 3.0, 200)                       # 1 cm steps
        np.testing.assert_allclose(extend_disparities(r, INC, 0.25, 0.3), r)

    def test_only_lowers(self):
        r = np.array([2.0, 2.0, 0.5, 6.0, 6.0, 1.0, 6.0])
        out = extend_disparities(r, 0.1, 0.25, 0.3)
        self.assertTrue(np.all(out <= r))

    def test_zero_beam_edge_ignored(self):
        r = np.array([0.0, 5.0, 5.0, 5.0])
        np.testing.assert_allclose(extend_disparities(r, 0.1, 0.25, 0.3), r)

    def test_short_and_empty(self):
        self.assertEqual(extend_disparities(np.zeros(0), INC, 0.25, 0.3).size, 0)
        np.testing.assert_allclose(extend_disparities(np.array([2.0]), INC, 0.25, 0.3), [2.0])

    def test_input_not_modified(self):
        r = np.array([1.0, 5.0, 5.0])
        extend_disparities(r, 0.1, 0.25, 0.3)
        np.testing.assert_allclose(r, [1.0, 5.0, 5.0])

    def test_aim_moves_away_from_corner_edge(self):
        """Corner on the right: deepest beams start right at the edge. With the
        extender the aim moves away from the edge by at least the extended width."""
        r = np.array([0.8] * 200 + [6.0] * 200 + [1.5] * 321)
        edge = 200
        plain = aim_index(r, 0, r.size - 1, "farthest")
        ext = extend_disparities(r, INC, 0.25, 0.3)
        moved = aim_index(ext, 0, r.size - 1, "farthest")
        self.assertGreater(moved - edge, plain - edge)


class MaxGapTest(unittest.TestCase):
    def test_longest_run(self):
        r = np.array([3, 3, 0, 3, 3, 3, 0.5, 3], dtype=float)
        self.assertEqual(max_gap(r, 1.0), (3, 5))

    def test_tie_takes_first(self):
        r = np.array([3, 3, 0, 3, 3], dtype=float)
        self.assertEqual(max_gap(r, 1.0), (0, 1))

    def test_threshold_is_strict(self):
        self.assertIsNone(max_gap(np.array([1.0, 1.0]), 1.0))

    def test_whole_array_free(self):
        self.assertEqual(max_gap(np.full(721, 5.0), 1.0), (0, 720))

    def test_run_at_end(self):
        r = np.array([0, 0, 2, 2, 2], dtype=float)
        self.assertEqual(max_gap(r, 1.0), (2, 4))

    def test_one_beam_and_empty(self):
        self.assertEqual(max_gap(np.array([2.0]), 1.0), (0, 0))
        self.assertIsNone(max_gap(np.zeros(0), 1.0))
        self.assertIsNone(max_gap(np.zeros(10), 1.0))

    def test_pipeline_box_ahead(self):
        """Box straight ahead at 1.5 m between walls: gap must not contain 0 deg."""
        raw = np.full(N, 6.0)
        ang = ANGLE_MIN + np.arange(N) * INC
        raw[np.abs(ang) < math.radians(5)] = 1.5
        r, i0 = preprocess(raw, ANGLE_MIN, INC, 180.0, 10.0, smooth_n=3)
        r = apply_bubble(r, INC, 0.2)
        s, e = max_gap(r, 1.0)
        centre = round((0 - ANGLE_MIN) / INC) - i0
        self.assertFalse(s <= centre <= e)


class AimIndexTest(unittest.TestCase):
    def test_centre(self):
        self.assertEqual(aim_index(np.ones(10), 2, 7, "centre"), 4)

    def test_farthest_single_peak(self):
        r = np.array([1, 2, 3, 6, 3, 2], dtype=float)
        self.assertEqual(aim_index(r, 0, 5, "farthest"), 3)

    def test_farthest_flat_plateau_gives_middle(self):
        r = np.full(101, 10.0)            # open straight, every beam at max_range
        self.assertEqual(aim_index(r, 0, 100, "farthest"), 50)

    def test_farthest_plateau_within_tol(self):
        r = np.array([1, 5.00, 5.02, 4.98, 1], dtype=float)
        self.assertEqual(aim_index(r, 0, 4, "farthest", tol=0.05), 2)

    def test_only_inside_gap(self):
        r = np.array([9, 9, 2, 3, 2, 9], dtype=float)   # deeper beams outside gap
        self.assertEqual(aim_index(r, 2, 4, "farthest"), 3)

    def test_one_beam_gap(self):
        self.assertEqual(aim_index(np.array([1, 4, 1.0]), 1, 1, "farthest"), 1)
        self.assertEqual(aim_index(np.array([1, 4, 1.0]), 1, 1, "centre"), 1)

    def test_gap_at_edges(self):
        r = np.array([5, 4, 3, 2], dtype=float)
        self.assertEqual(aim_index(r, 0, 3, "farthest"), 0)
        self.assertEqual(aim_index(r, 3, 3, "centre"), 3)

    def test_bad_input_raises(self):
        with self.assertRaises(ValueError):
            aim_index(np.ones(5), 0, 4, "middle")
        with self.assertRaises(ValueError):
            aim_index(np.ones(5), 3, 5)
        with self.assertRaises(ValueError):
            aim_index(np.ones(5), 4, 2)
        with self.assertRaises(ValueError):
            aim_index(np.zeros(0), 0, 0)

    def test_pipeline_aims_away_from_box(self):
        """Box straight ahead: the aim beam is not near 0 deg."""
        raw = np.full(N, 6.0)
        ang = ANGLE_MIN + np.arange(N) * INC
        raw[np.abs(ang) < math.radians(5)] = 1.5
        r, i0 = preprocess(raw, ANGLE_MIN, INC, 180.0, 10.0, smooth_n=3)
        r = apply_bubble(r, INC, 0.2)
        s, e = max_gap(r, 1.0)
        i = aim_index(r, s, e, "farthest")
        self.assertGreater(abs(ANGLE_MIN + (i0 + i) * INC), math.radians(10))


class SteerTest(unittest.TestCase):
    MAX = 0.10   # car limit (rad), BUILD_TRACK until S0.4 says otherwise

    def straight_index(self):
        return round((0.0 - ANGLE_MIN) / INC)      # beam 540 of 1081

    def test_straight_ahead_is_zero(self):
        self.assertAlmostEqual(steer_from_index(self.straight_index(), ANGLE_MIN, INC, self.MAX), 0.0, places=9)

    def test_small_left_not_clamped(self):
        i = self.straight_index() + 20           # +5 deg = +0.0873 rad
        self.assertAlmostEqual(steer_from_index(i, ANGLE_MIN, INC, self.MAX), math.radians(5), places=9)

    def test_small_right_not_clamped(self):
        i = self.straight_index() - 20
        self.assertAlmostEqual(steer_from_index(i, ANGLE_MIN, INC, self.MAX), -math.radians(5), places=9)

    def test_left_clamped(self):
        self.assertEqual(steer_from_index(N - 1, ANGLE_MIN, INC, self.MAX), self.MAX)

    def test_right_clamped(self):
        self.assertEqual(steer_from_index(0, ANGLE_MIN, INC, self.MAX), -self.MAX)

    def test_exactly_at_limit(self):
        self.assertAlmostEqual(steer_from_index(0, 0.10, INC, self.MAX), 0.10, places=12)

    def test_sim_limit_wider(self):
        i = self.straight_index() + 40           # +10 deg = 0.1745 rad
        self.assertAlmostEqual(steer_from_index(i, ANGLE_MIN, INC, 0.4189), math.radians(10), places=9)

    def test_bad_limit_raises(self):
        with self.assertRaises(ValueError):
            steer_from_index(0, ANGLE_MIN, INC, 0.0)

    def test_pipeline_box_ahead_steers_away_within_limit(self):
        raw = np.full(N, 6.0)
        ang = ANGLE_MIN + np.arange(N) * INC
        raw[np.abs(ang) < math.radians(5)] = 1.5
        raw[ang < math.radians(-40)] = 0.8        # close wall on the right
        r, i0 = preprocess(raw, ANGLE_MIN, INC, 180.0, 10.0, smooth_n=3)
        r = apply_bubble(r, INC, 0.2)
        s, e = max_gap(r, 1.0)
        steer = steer_from_index(i0 + aim_index(r, s, e), ANGLE_MIN, INC, self.MAX)
        self.assertEqual(steer, self.MAX)        # wall right, box ahead -> full left


class SpeedRuleTest(unittest.TestCase):
    # car-like values: 0.5..1.0 m/s, stop < 0.4 m, full speed beyond 2 m, steer limit 0.10 rad
    K = dict(v_min=0.5, v_max=1.0, stop_dist=0.4, slow_dist=2.0, max_steer=0.10)

    def v(self, steer, closest, **kw):
        return speed_rule(steer, closest, **{**self.K, **kw})

    def test_straight_and_far_is_vmax(self):
        self.assertAlmostEqual(self.v(0.0, 5.0), 1.0)

    def test_full_steer_is_vmin(self):
        self.assertAlmostEqual(self.v(0.10, 5.0), 0.5)
        self.assertAlmostEqual(self.v(-0.10, 5.0), 0.5)

    def test_half_steer_is_halfway(self):
        self.assertAlmostEqual(self.v(0.05, 5.0), 0.75)

    def test_steer_beyond_limit_capped(self):
        self.assertAlmostEqual(self.v(0.3, 5.0), 0.5)

    def test_close_obstacle_slows(self):
        self.assertAlmostEqual(self.v(0.0, 1.2), 0.75)   # halfway between 0.4 and 2.0
        self.assertAlmostEqual(self.v(0.0, 0.4), 0.5)    # exactly at stop_dist -> v_min

    def test_takes_smaller_cap(self):
        self.assertAlmostEqual(self.v(0.08, 1.2), 0.6)   # turn cap 0.6 < dist cap 0.75

    def test_stop_inside_stop_dist(self):
        self.assertEqual(self.v(0.0, 0.39), 0.0)

    def test_unknown_or_blocked_stops(self):
        self.assertEqual(self.v(0.0, float("nan")), 0.0)
        self.assertEqual(self.v(0.0, 0.0), 0.0)
        self.assertEqual(self.v(0.0, -1.0), 0.0)

    def test_inf_closest_is_far(self):
        self.assertAlmostEqual(self.v(0.0, float("inf")), 1.0)

    def test_never_above_vmax(self):
        self.assertLessEqual(self.v(0.0, 100.0), 1.0)

    def test_bad_params_raise(self):
        for bad in (dict(v_min=1.5), dict(v_min=-0.1), dict(stop_dist=2.0), dict(stop_dist=0.0),
                    dict(max_steer=0.0)):
            with self.assertRaises(ValueError):
                self.v(0.0, 5.0, **bad)


class FtgStepTest(unittest.TestCase):
    P = FtgParams(max_steer=0.10)

    def scan(self):
        return np.full(N, 6.0), ANGLE_MIN + np.arange(N) * INC

    def corridor(self, half_width=0.8):
        ang = ANGLE_MIN + np.arange(N) * INC
        with np.errstate(divide="ignore"):
            return np.minimum(half_width / np.abs(np.sin(ang)), 10.0), ang

    def test_straight_corridor_goes_straight(self):
        """Walls 0.8 m left and right: aim straight ahead at full speed (walls are beside, not ahead)."""
        raw, _ = self.corridor()
        out = ftg_step(raw, ANGLE_MIN, INC, self.P)
        self.assertLess(abs(out.steer), math.radians(0.5))
        self.assertGreater(out.closest, self.P.slow_dist)      # 0.8 / sin(20 deg) = 2.34 m
        self.assertAlmostEqual(out.speed, self.P.v_max)

    def test_box_ahead_wall_right_turns_left_and_slows(self):
        raw, ang = self.scan()
        raw[np.abs(ang) < math.radians(5)] = 1.5
        raw[ang < math.radians(-40)] = 0.8
        out = ftg_step(raw, ANGLE_MIN, INC, self.P)
        self.assertEqual(out.steer, self.P.max_steer)
        self.assertLess(out.speed, self.P.v_max)
        self.assertGreater(out.speed, 0.0)

    def test_wall_close_ahead_stops(self):
        raw, _ = self.scan()
        raw[:] = 0.3
        out = ftg_step(raw, ANGLE_MIN, INC, self.P)
        self.assertEqual(out.speed, 0.0)

    def test_box_beside_steers_away_and_keeps_moving(self):
        raw, ang = self.corridor()
        raw[np.abs(ang - math.radians(60)) < math.radians(3)] = 0.6   # box beside, 60 deg left
        out = ftg_step(raw, ANGLE_MIN, INC, self.P)
        self.assertLess(out.steer, 0.0)                  # away from the box (right)
        self.assertGreater(out.speed, 0.0)               # box is beside the path: no stop

    def test_box_close_ahead_stops(self):
        raw, ang = self.scan()
        raw[np.abs(ang) < math.radians(5)] = 0.3
        self.assertEqual(ftg_step(raw, ANGLE_MIN, INC, self.P).speed, 0.0)

    def no_return_wall_scene(self):
        """Walls at 0.9 m all round, a real opening 4 m deep at +/-25 deg, and the
        right wall (-90..-35 deg) returns nothing (LakiBeam dropout)."""
        raw, ang = self.scan()
        raw[:] = 0.9
        raw[np.abs(ang) < math.radians(25)] = 4.0
        raw[(ang > math.radians(-90)) & (ang < math.radians(-35))] = np.inf
        return raw

    def test_no_return_free_aims_into_unseen_wall(self):
        """Documents the sim rule's risk on the car: it steers full right, into the wall."""
        out = ftg_step(self.no_return_wall_scene(), ANGLE_MIN, INC,
                       FtgParams(max_steer=0.315, no_return_free=True))
        self.assertEqual(out.steer, -0.315)

    def test_no_return_blocked_takes_the_real_opening(self):
        out = ftg_step(self.no_return_wall_scene(), ANGLE_MIN, INC,
                       FtgParams(max_steer=0.315, no_return_free=False))
        self.assertLess(abs(out.steer), math.radians(1))
        self.assertGreater(out.speed, 0.0)

    def test_all_inf_stops_when_no_return_blocked(self):
        out = ftg_step(np.full(N, np.inf), ANGLE_MIN, INC, FtgParams(no_return_free=False))
        self.assertEqual((out.speed, out.steer, out.aim), (0.0, 0.0, -1))

    def test_all_nan_stops(self):
        out = ftg_step(np.full(N, np.nan), ANGLE_MIN, INC, self.P)
        self.assertEqual((out.speed, out.steer, out.aim), (0.0, 0.0, -1))

    def test_empty_scan_stops(self):
        out = ftg_step(np.zeros(0), ANGLE_MIN, INC, self.P)
        self.assertEqual((out.speed, out.aim, out.gap), (0.0, -1, ()))

    def test_no_free_gap_stops(self):
        raw, _ = self.scan()
        raw[:] = 0.9           # beyond stop_dist but nothing beyond min_free
        out = ftg_step(raw, ANGLE_MIN, INC, self.P)
        self.assertEqual(out.speed, 0.0)

    def test_gap_and_aim_in_original_indices(self):
        raw, ang = self.scan()
        raw[ang > math.radians(10)] = 0.8        # left side blocked
        out = ftg_step(raw, ANGLE_MIN, INC, self.P)
        s, e = out.gap
        self.assertTrue(s <= out.aim <= e)
        self.assertLess(ANGLE_MIN + out.aim * INC, math.radians(10))

    def test_steer_never_above_limit(self):
        raw, ang = self.scan()
        raw[ang < math.radians(60)] = 0.8        # only far left is free
        out = ftg_step(raw, ANGLE_MIN, INC, self.P)
        self.assertLessEqual(abs(out.steer), self.P.max_steer)


class ParamFileTest(unittest.TestCase):
    """The YAML files override FtgParams defaults: check they hold the values the
    offline laps were run with (sim run 2 on 1 Dec ran 'farthest' from a stale YAML)."""

    def load(self, name):
        import yaml
        return yaml.safe_load((ROOT / "config/behavior" / name).read_text())["ftg"]["ros__parameters"]

    def test_every_param_present_with_right_type(self):
        from dataclasses import fields
        for name in ("ftg_sim.yaml", "ftg_car.yaml"):
            p = self.load(name)
            for f in fields(FtgParams):
                self.assertIn(f.name, p, f"{name}: {f.name} missing")
                self.assertIs(type(p[f.name]), type(f.default), f"{name}: {f.name} type")

    def test_tested_algorithm_settings(self):
        for name in ("ftg_sim.yaml", "ftg_car.yaml"):
            p = self.load(name)
            self.assertEqual(p["aim_mode"], "centre", name)
            self.assertGreater(p["disparity_threshold"], 0.0, name)

    def test_car_safety_settings(self):
        p = self.load("ftg_car.yaml")
        self.assertEqual(p["drive_topic"], "/drive_shadow")
        self.assertLessEqual(p["v_max"], 1.0)
        self.assertLessEqual(p["max_steer"], 0.6)
        self.assertIs(p["no_return_free"], False)     # decision 006: unknown = blocked on the car


if __name__ == "__main__":
    unittest.main()
