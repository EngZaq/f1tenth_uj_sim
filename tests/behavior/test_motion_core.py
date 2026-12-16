"""Tests for tools/behavior/motion_core.py (M2, task 2.2)."""
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools' / 'behavior'))
from frenet_core import _build  # noqa: E402
from motion_core import (CROSSING, ONCOMING, SAME, STATIC, UNSURE, ClassVote, MotionParams, classify,  # noqa: E402
                         corridor_window, frenet_velocity, predict_sd)
from tracker_core import Tracker  # noqa: E402


def circle_path(R=1.5, n=300):
    th = np.linspace(0, 2 * np.pi, n, endpoint=False)
    return _build(R * np.cos(th), R * np.sin(th), np.full(n, np.nan), closed=True)    # counter-clockwise


def straight_path(L=10.0):
    x = np.arange(0, L, 0.1)
    return _build(x, np.zeros_like(x), np.full(x.size, np.nan), closed=False)


class Params(unittest.TestCase):
    def test_bad_values(self):
        for bad in (dict(v_static=0), dict(cross_ratio=-1), dict(horizon_s=float('nan')), dict(hold_s=-0.1)):
            with self.assertRaises(ValueError, msg=bad):
                MotionParams(**bad)


class FrenetVelocity(unittest.TestCase):
    def test_straight(self):
        p = straight_path()
        s, d, vs, vd = frenet_velocity(p, 3.0, 0.4, 0.3, -0.1)
        self.assertAlmostEqual(s, 3.0, places=6)
        self.assertAlmostEqual(d, 0.4, places=6)
        self.assertAlmostEqual(vs, 0.3, places=6)
        self.assertAlmostEqual(vd, -0.1, places=6)

    def test_on_a_bend_along_is_along(self):
        """Top of a counter-clockwise circle: moving in -x is moving along the path."""
        p = circle_path()
        _, d, vs, vd = frenet_velocity(p, 0.0, 1.5, -0.3, 0.0)
        self.assertAlmostEqual(d, 0.0, delta=0.01)
        self.assertAlmostEqual(vs, 0.3, delta=0.01)
        self.assertAlmostEqual(vd, 0.0, delta=0.01)


class Classify(unittest.TestCase):
    def test_classes(self):
        self.assertEqual(classify(0.03, 0.02, 0.02), STATIC)
        self.assertEqual(classify(0.3, 0.05, 0.02), SAME)
        self.assertEqual(classify(-0.3, 0.05, 0.02), ONCOMING)
        self.assertEqual(classify(0.1, 0.3, 0.02), CROSSING)
        self.assertEqual(classify(0.0, -0.4, 0.02), CROSSING)

    def test_unsure(self):
        self.assertEqual(classify(0.3, 0.0, 0.3), UNSURE)                         # velocity not known yet
        self.assertEqual(classify(np.nan, 0.0, 0.01), UNSURE)

    def test_edges(self):
        self.assertEqual(classify(0.0999, 0.0, 0.01), STATIC)
        self.assertEqual(classify(0.2, 0.2, 0.01), CROSSING)                      # exactly 45 deg
        self.assertEqual(classify(0.2, 0.199, 0.01), SAME)


class Vote(unittest.TestCase):
    def test_first_sample_reported_then_hold(self):
        v = ClassVote(MotionParams(hold_s=0.2))
        self.assertEqual(v.update(1, STATIC, 0.0), STATIC)
        self.assertEqual(v.update(1, SAME, 0.05), STATIC)
        self.assertEqual(v.update(1, SAME, 0.20), STATIC)                         # held 0.15 s
        self.assertEqual(v.update(1, SAME, 0.26), SAME)                           # held 0.21 s

    def test_flicker_resets(self):
        v = ClassVote(MotionParams(hold_s=0.2))
        v.update(1, STATIC, 0.0)
        v.update(1, SAME, 0.05)
        v.update(1, STATIC, 0.15)                                                 # back: candidate cleared
        self.assertEqual(v.update(1, SAME, 0.30), STATIC)
        self.assertEqual(v.update(1, SAME, 0.51), SAME)

    def test_forget(self):
        v = ClassVote()
        v.update(1, SAME, 0.0)
        v.update(2, STATIC, 0.0)
        v.forget({2})
        self.assertEqual(set(v.state), {2})


class Predict(unittest.TestCase):
    def test_straight_crossing(self):
        p = straight_path()
        t, s, d = predict_sd(p, 3.0, -0.6, 0.0, 0.4, MotionParams(horizon_s=1.5, step_s=0.5))
        np.testing.assert_allclose(t, [0, 0.5, 1.0, 1.5])
        np.testing.assert_allclose(s, 3.0, atol=1e-6)
        np.testing.assert_allclose(d, [-0.6, -0.4, -0.2, 0.0], atol=1e-6)


class Corridor(unittest.TestCase):
    def test_crossing_enters_and_leaves(self):
        t = np.arange(0, 3.01, 0.1)
        d = -1.0 + 0.5 * t                                                        # crosses d = 0 at t = 2
        w = corridor_window(t, np.full_like(t, 2.0), d, 0.0, 0.0, 0.31, 3.0)   # 0.31: away from the float edge
        self.assertAlmostEqual(w[0], 1.4, places=6)
        self.assertAlmostEqual(w[1], 2.6, places=6)

    def test_behind_or_too_far_or_beside(self):
        t = np.arange(0, 1.6, 0.1)
        self.assertIsNone(corridor_window(t, np.full_like(t, -1.0), np.zeros_like(t), 0.0, 0.0, 0.3, 3.0))
        self.assertIsNone(corridor_window(t, np.full_like(t, 5.0), np.zeros_like(t), 0.0, 0.0, 0.3, 3.0))
        self.assertIsNone(corridor_window(t, np.full_like(t, 1.0), np.full_like(t, 0.8), 0.0, 0.0, 0.3, 3.0))

    def test_wraps_on_closed_path(self):
        t = np.array([0.0])
        self.assertEqual(corridor_window(t, [0.5], [0.0], 9.5, 0.0, 0.3, 2.0, path_length=10.0), (0.0, 0.0))


class EndToEnd(unittest.TestCase):
    """Tracker -> Frenet -> class on a circle track: a box pulled along the lane, one across it, one still."""

    def run_case(self, pos_fn, n=45, seed=0):
        p = circle_path()
        tr, vote, rng = Tracker(), ClassVote(), np.random.default_rng(seed)
        cls = None
        for k in range(n):
            t = k / 30.0
            out = tr.step(t, np.asarray(pos_fn(t)) + rng.normal(0, 0.02, 2))
            for o in out:
                s, d, vs, vd = frenet_velocity(p, o['x'], o['y'], o['vx'], o['vy'])
                cls = vote.update(o['id'], classify(vs, vd, o['std_vel']), t)
        return cls

    def test_along_the_bend_is_same(self):
        self.assertEqual(self.run_case(lambda t: [1.5 * np.cos(0.2 * t), 1.5 * np.sin(0.2 * t)]), SAME)

    def test_against_is_oncoming(self):
        self.assertEqual(self.run_case(lambda t: [1.5 * np.cos(-0.2 * t), 1.5 * np.sin(-0.2 * t)]), ONCOMING)

    def test_across_is_crossing(self):
        self.assertEqual(self.run_case(lambda t: [1.0 + 0.3 * t, 0.0]), CROSSING)  # radial = across the lane

    def test_still_is_static(self):
        self.assertEqual(self.run_case(lambda t: [0.0, 1.5]), STATIC)


if __name__ == '__main__':
    unittest.main()


class MovingLayerTests(unittest.TestCase):
    """F29: trail / yield decisions on a straight path, car at s = 0 (front at 0.305), d = 0."""

    def run_layer(self, pos_fn, n=45, s_car=0.0, p=None, seed=0):
        from motion_core import MovingLayer
        lay, path, rng = MovingLayer(p), straight_path(20.0), np.random.default_rng(seed)
        out = None
        for k in range(n):
            t = k / 30.0
            out = lay.step(t, np.atleast_2d(pos_fn(t)) + rng.normal(0, 0.02, 2), s_car, 0.0, path)
        return lay, out

    def test_params(self):
        from motion_core import MovingParams
        with self.assertRaises(ValueError):
            MovingParams(clear_s=1.5)                       # requirement: go <= 1 s after clear
        with self.assertRaises(ValueError):
            MovingParams(gap_min=0)

    def test_still_box_ahead_is_not_moving(self):
        lay, out = self.run_layer(lambda t: [2.0, 0.0])
        self.assertEqual(out['action'], 'NONE')
        self.assertEqual(lay.moving_xy().shape, (0, 2))

    def test_same_direction_ahead_trails_below_the_object_speed_when_too_close(self):
        lay, out = self.run_layer(lambda t: [1.2 + 0.3 * t, 0.0])        # gap ~0.8 + .. < 1.0 + 0.3
        self.assertEqual(out['action'], 'TRAIL')
        self.assertLess(out['v_limit'], 0.3)
        self.assertEqual(lay.moving_xy().shape, (1, 2))

    def test_same_direction_far_ahead_lets_car_go_faster(self):
        _, out = self.run_layer(lambda t: [2.4 + 0.3 * t, 0.0])          # gap ~2.4 m > 1.3 m wanted, inside 3 m
        self.assertEqual(out['action'], 'TRAIL')
        self.assertGreater(out['v_limit'], 0.3)

    def test_same_direction_beside_the_car_corridor_is_ignored(self):
        _, out = self.run_layer(lambda t: [1.5 + 0.3 * t, 0.9])
        self.assertEqual(out['action'], 'NONE')

    def test_crossing_into_the_corridor_yields_then_goes_after_clear_s(self):
        from motion_core import MovingLayer, MovingParams
        lay, path = MovingLayer(MovingParams(clear_s=0.5)), straight_path(20.0)
        rng = np.random.default_rng(1)
        acts = []
        for k in range(150):                                              # 5 s: crosses y -0.8 -> +1.2 at 0.4 m/s
            t = k / 30.0
            y = -0.8 + 0.4 * t
            out = lay.step(t, np.array([[2.0, y]]) + rng.normal(0, 0.02, 2), 0.0, 0.0, path)
            acts.append((t, out['action'], y))
        yt = [t for t, a, y in acts if a == 'YIELD']
        self.assertTrue(yt, 'never yielded')
        self.assertLess(yt[0], 1.5)                                       # before it reaches the line (t = 2.0)
        y_last = [y for t, a, y in acts if a == 'YIELD'][-1]
        self.assertGreater(y_last, 0.40)                                  # held until past the corridor
        self.assertLess(yt[-1] - [t for t, a, y in acts if a == 'YIELD' and y > 0.4 + 0.125][0]
                        if any(a == 'YIELD' and y > 0.525 for t, a, y in acts) else 0.0, 1.0)
        self.assertEqual(acts[-1][1], 'NONE')

    def test_crossing_behind_the_car_does_not_yield(self):
        lay, out = self.run_layer(lambda t: [-1.0, -0.8 + 0.4 * t], n=90)
        self.assertNotEqual(out['action'], 'YIELD')

    def test_oncoming_in_corridor_yields(self):
        # 16 Dec: 2 s (was 1.5 s): with the displacement gate (F30) a 0.3 m/s object is called moving after 0.35 m
        _, out = self.run_layer(lambda t: [2.8 - 0.3 * t, 0.0], n=60)
        self.assertEqual(out['action'], 'YIELD')

    def test_still_box_that_slides_is_not_moving(self):
        # F30, real bag 181248: a still box seen from the passing car slides back and forth up to 0.27 m in 1.5 s
        # and reads up to 0.30 m/s; it must never be called moving (it caused false YIELD / TRAIL without the gate)
        for f in (0.2, 0.33, 0.5):
            lay, path = None, None
            from motion_core import MovingLayer
            lay, path, rng = MovingLayer(), straight_path(20.0), np.random.default_rng(1)
            acts = set()
            for k in range(240):
                t = k / 30.0
                y = 0.12 * np.sin(2 * np.pi * f * t)          # +-0.12 m slide, up to 0.15-0.38 m/s
                out = lay.step(t, np.atleast_2d([2.0, y]) + rng.normal(0, 0.02, 2), 0.0, 0.0, path)
                acts.add(out['action'])
                self.assertTrue(all(o['cls'] in ('STATIC', 'UNSURE') for o in out['objects']), (f, t, out['objects']))
            self.assertEqual(acts, {'NONE'}, f)

    def test_crossing_at_0p4_is_called_moving_within_1p3_s(self):
        from motion_core import MovingLayer
        lay, path, rng = MovingLayer(), straight_path(20.0), np.random.default_rng(2)
        first = None
        for k in range(90):
            t = k / 30.0
            out = lay.step(t, np.atleast_2d([2.5, -0.9 + 0.4 * t]) + rng.normal(0, 0.02, 2), 0.0, 0.0, path)
            if first is None and any(o['cls'] == 'CROSSING' for o in out['objects']):
                first = t
        self.assertIsNotNone(first)
        self.assertLess(first, 1.3)


class DisplacementGateTests(unittest.TestCase):
    def test_window_and_gate(self):
        from motion_core import DisplacementGate, MotionParams
        g = DisplacementGate(MotionParams(disp_min=0.35, disp_window=1.5))
        self.assertEqual(g.gate('SAME', 1, 0.0, 0.0, 0.0), 'STATIC')          # first sample: moved 0
        self.assertEqual(g.gate('SAME', 1, 1.0, 0.30, 0.0), 'STATIC')         # 0.30 < 0.35
        self.assertEqual(g.gate('SAME', 1, 1.4, 0.40, 0.0), 'SAME')           # 0.40 from the start
        self.assertEqual(g.gate('UNSURE', 1, 1.5, 0.40, 0.0), 'UNSURE')       # not a moving class: unchanged
        for k in range(20):                                                    # stands still for 2 s
            c = g.gate('SAME', 1, 1.6 + 0.1 * k, 0.40, 0.0)
        self.assertEqual(c, 'STATIC')                                          # window forgot the old start
        g.forget(set())
        self.assertEqual(g.hist, {})

    def test_params_refused(self):
        from motion_core import MotionParams
        for bad in (dict(disp_min=0.0), dict(disp_window=-1.0), dict(disp_min=float('nan'))):
            with self.assertRaises(ValueError):
                MotionParams(**bad)


class BehaviourDriverMovingOff(unittest.TestCase):
    def test_default_has_no_moving_layer(self):
        from behavior_driver_core import BehaviorDriverParams
        self.assertIsNone(BehaviorDriverParams().moving)
