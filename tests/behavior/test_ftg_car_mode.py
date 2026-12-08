#!/usr/bin/env python3
"""Offline tests for the car mode of Follow-the-Gap (Phase 2c, 6 Dec). No ROS required.

Covers the external review of 5 Dec:
  W1  one silent beam straight ahead flipped the car to full lock -> fill_unknown_max (P3)
  W5  the raw beam angle was sent as the wheel angle             -> steer_mode pursuit (P2)
  and the team-driver contract ftg_desired() (P1) used by reactive_driver mode:=ftg.
The sim defaults (fill 0, steer_mode angle) keep every older test and sim run unchanged.
"""
import math
import pathlib
import sys
import unittest

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools/behavior"))
import ftg_core as F  # noqa: E402

# LakiBeam on the car (team physical_path_guard / LIDAR_SETTINGS_REVIEW_2026-12-04)
N = 1440
INC = math.radians(0.25)
ANGLE_MIN = math.radians(-135.75)
ANG = ANGLE_MIN + np.arange(N) * INC
I_ZERO = int(np.argmin(np.abs(ANG)))


def car_params(**kw):
    """The values of config/behavior/ftg_car.yaml (checked by CarYamlTest below)."""
    p = dict(max_steer=0.315, v_min=0.4, v_max=0.8, stop_dist=0.5, slow_dist=2.0,
             no_return_free=False, fill_unknown_max=6, steer_mode="pursuit",
             lidar_x=0.215, wheelbase=0.26, pursuit_max_dist=1.2)
    p.update(kw)
    return F.FtgParams(**p)


def lane(width, end=6.0):
    """Car centred in a straight lane of `width` m, end wall `end` m ahead of the laser."""
    h = width / 2
    s, c = np.sin(ANG), np.cos(ANG)
    with np.errstate(divide="ignore", invalid="ignore"):
        side = np.where(s > 1e-9, h / s, np.where(s < -1e-9, -h / s, np.inf))
        front = np.where(c > 1e-9, end / c, np.inf)
    return np.minimum(side, front)


def silent(r, k):
    """k beams starting at 0 deg return nothing (LakiBeam: inf)."""
    r = r.copy()
    r[I_ZERO:I_ZERO + k] = np.inf
    return r


class FillUnknownTest(unittest.TestCase):
    def test_single_unknown_takes_nearer_neighbour(self):
        r = np.array([2.0, 3.0, 0.0, 5.0, 4.0])
        np.testing.assert_allclose(F.fill_short_unknown(r, 6), [2.0, 3.0, 3.0, 5.0, 4.0])

    def test_run_up_to_max_filled(self):
        r = np.array([4.0, 0, 0, 0, 0, 0, 0, 2.5])
        np.testing.assert_allclose(F.fill_short_unknown(r, 6), [4.0] + [2.5] * 6 + [2.5])

    def test_run_longer_than_max_stays_blocked(self):
        r = np.array([4.0] + [0.0] * 7 + [2.5])
        np.testing.assert_array_equal(F.fill_short_unknown(r, 6), r)

    def test_run_at_the_edge_stays_blocked(self):
        r = np.array([0.0, 0.0, 3.0, 3.0, 0.0])
        np.testing.assert_array_equal(F.fill_short_unknown(r, 6), r)

    def test_off_when_zero(self):
        r = np.array([3.0, 0.0, 3.0])
        np.testing.assert_array_equal(F.fill_short_unknown(r, 0), r)

    def test_never_more_free_space_than_the_neighbours(self):
        rng = np.random.default_rng(1)
        r = rng.uniform(0.3, 8.0, 500)
        r[rng.random(500) < 0.2] = 0.0
        out = F.fill_short_unknown(r, 6)
        filled = (r == 0) & (out > 0)
        for i in np.flatnonzero(filled):
            left = r[:i][r[:i] > 0][-1]
            right = r[i + 1:][r[i + 1:] > 0][0]
            self.assertLessEqual(out[i], min(left, right) + 1e-12)

    def test_input_not_modified(self):
        r = np.array([3.0, 0.0, 3.0])
        F.fill_short_unknown(r, 6)
        self.assertEqual(r[1], 0.0)


class PursuitSteerTest(unittest.TestCase):
    def test_target_3m_at_10deg_is_small(self):
        """Review W5: raw angle 0.175 rad, pure pursuit from the rear axle ~0.03 rad."""
        p = car_params(lidar_x=0.0, pursuit_max_dist=5.0)
        a = math.radians(10)
        st = F.steer_to_target(a, 3.0, p)
        self.assertAlmostEqual(st, math.atan(2 * 0.26 * math.sin(a) / 3.0), places=6)
        self.assertLess(st, 0.035)

    def test_angle_mode_is_the_beam_angle(self):
        p = car_params(steer_mode="angle")
        self.assertAlmostEqual(F.steer_to_target(math.radians(5), 3.0, p), math.radians(5))

    def test_sign_and_limit(self):
        p = car_params()
        self.assertGreater(F.steer_to_target(math.radians(30), 1.0, p), 0)
        self.assertLess(F.steer_to_target(math.radians(-30), 1.0, p), 0)
        self.assertLessEqual(abs(F.steer_to_target(math.radians(89), 0.3, p)), 0.315)

    def test_target_distance_capped(self):
        p = car_params()
        a = math.radians(20)
        self.assertAlmostEqual(F.steer_to_target(a, 8.0, p), F.steer_to_target(a, 1.2, p))

    def test_bad_mode_raises(self):
        with self.assertRaises(ValueError):
            F.steer_to_target(0.1, 2.0, car_params(steer_mode="wild"))


class ReviewLaneTableTest(unittest.TestCase):
    """Review W1 table: car centred, LakiBeam geometry, car YAML values.
    Before the fix: 1.1 m lane 0.000 -> -0.292 rad, 2.2 / 2.6 m lanes -> +0.315 (full lock)."""

    def test_centred_lanes_with_silent_beams_go_straight(self):
        p = car_params()
        for w in (1.1, 2.2, 2.6):
            for k in (0, 1, 2, 3, 4):
                out = F.ftg_step(silent(lane(w), k), ANGLE_MIN, INC, p)
                with self.subTest(lane=w, silent=k):
                    self.assertGreater(out.speed, 0.0)
                    self.assertLess(abs(out.steer), 0.05)

    def test_old_car_rule_shows_the_bug(self):
        """Documents why the fix exists: fill off + raw angle = full lock in a 2.2 m lane."""
        p = car_params(fill_unknown_max=0, steer_mode="angle")
        out = F.ftg_step(silent(lane(2.2), 1), ANGLE_MIN, INC, p)
        self.assertAlmostEqual(abs(out.steer), 0.315, places=3)

    def test_long_dropout_still_blocked(self):
        """A run longer than fill_unknown_max stays unknown = blocked (decision 006 kept)."""
        p = car_params()
        r = lane(2.2)
        r[(ANG > math.radians(-1)) & (ANG < math.radians(4))] = np.inf     # 20 beams ahead
        out = F.ftg_step(r, ANGLE_MIN, INC, p)
        a = ANGLE_MIN + out.aim * INC
        self.assertFalse(math.radians(-1) < a < math.radians(4))


class FtgDesiredTest(unittest.TestCase):
    """P1: the contract of the team's reactive_driver gap_desired(a, r, p) -> (steer | None, info)."""

    def test_same_steer_as_ftg_step(self):
        p = car_params()
        for r in (lane(1.1), silent(lane(2.2), 1), lane(2.6, end=3.0)):
            st, info = F.ftg_desired(ANG, r, p)
            self.assertAlmostEqual(st, F.ftg_step(r, ANGLE_MIN, INC, p).steer)
            self.assertEqual(info["reason"], "FTG")

    def test_sim_mode_same_as_ftg_step(self):
        p = F.FtgParams(max_steer=0.4189)
        r = lane(1.6)
        r[(ANG > math.radians(-5)) & (ANG < math.radians(8))] = 1.5            # box ahead
        st, _ = F.ftg_desired(ANG, r, p)
        self.assertAlmostEqual(st, F.ftg_step(r, ANGLE_MIN, INC, p).steer)

    def test_no_gap_is_none(self):
        p = car_params()
        st, info = F.ftg_desired(ANG, np.full(N, 0.6), p)
        self.assertIsNone(st)
        self.assertEqual(info["reason"], "NO_GAP")

    def test_all_unknown_is_none(self):
        st, info = F.ftg_desired(ANG, np.full(N, np.inf), car_params())
        self.assertIsNone(st)
        self.assertEqual(info["reason"], "NO_GAP")

    def test_box_ahead_steers_away(self):
        p = car_params()
        r = lane(2.2)
        r[(ANG > math.radians(-12)) & (ANG < math.radians(4))] = 1.4            # box right of centre
        st, info = F.ftg_desired(ANG, r, p)
        self.assertGreater(st, 0.02)                                             # left
        self.assertGreater(info["aim_deg"], 4.0)

    def test_short_or_empty_input_is_none(self):
        self.assertIsNone(F.ftg_desired(np.zeros(0), np.zeros(0), car_params())[0])
        self.assertIsNone(F.ftg_desired(np.zeros(1), np.ones(1), car_params())[0])


class CarYamlTest(unittest.TestCase):
    def load(self, name):
        import yaml
        return yaml.safe_load((ROOT / "config/behavior" / name).read_text())["ftg"]["ros__parameters"]

    def test_car_values(self):
        p = self.load("ftg_car.yaml")
        self.assertEqual(p["steer_mode"], "pursuit")
        self.assertEqual(p["fill_unknown_max"], 6)
        self.assertAlmostEqual(p["lidar_x"], 0.215)
        self.assertAlmostEqual(p["wheelbase"], 0.26)
        for k, v in car_params().__dict__.items():
            if k in ("max_steer", "v_min", "v_max", "stop_dist", "slow_dist", "no_return_free",
                     "fill_unknown_max", "steer_mode", "lidar_x", "wheelbase", "pursuit_max_dist"):
                self.assertEqual(p[k], v, k)

    def test_sim_unchanged(self):
        p = self.load("ftg_sim.yaml")
        self.assertEqual(p["steer_mode"], "angle")
        self.assertEqual(p["fill_unknown_max"], 0)

    def test_no_stale_drive_auto_text(self):
        for f in ("config/behavior/ftg_car.yaml", "tools/behavior/ftg_node.py"):
            self.assertNotIn("/drive_auto", (ROOT / f).read_text(), f)


if __name__ == "__main__":
    unittest.main()


class UnknownAheadTest(unittest.TestCase):
    """P4 (review W2): silent beams straight ahead must not count as a clear road.
    Car: unknown_ahead_slow true -> speed capped at v_min while unknown beams remain (after the short-run fill)
    inside the cone the car's path covers at the stop distance. Sim: off (unchanged)."""

    def test_long_dropout_ahead_slows_to_v_min(self):
        p = car_params(unknown_ahead_slow=True)
        r = lane(2.2)
        r[(ANG > math.radians(-2.5)) & (ANG < math.radians(2.5))] = np.inf      # 20 silent beams
        out = F.ftg_step(r, ANGLE_MIN, INC, p)
        self.assertGreater(out.speed, 0.0)
        self.assertLessEqual(out.speed, p.v_min + 1e-9)

    def test_clear_lane_keeps_speed(self):
        p = car_params(unknown_ahead_slow=True)
        self.assertGreater(F.ftg_step(lane(2.2), ANGLE_MIN, INC, p).speed, p.v_min + 0.1)

    def test_short_dropout_is_filled_not_slowed(self):
        p = car_params(unknown_ahead_slow=True)
        out = F.ftg_step(silent(lane(2.2), 3), ANGLE_MIN, INC, p)
        self.assertGreater(out.speed, p.v_min + 0.1)

    def test_unknown_outside_the_cone_keeps_speed(self):
        p = car_params(unknown_ahead_slow=True)
        r = lane(2.2)
        r[(ANG > math.radians(40)) & (ANG < math.radians(50))] = np.inf
        self.assertGreater(F.ftg_step(r, ANGLE_MIN, INC, p).speed, p.v_min + 0.1)

    def test_off_by_default_sim_unchanged(self):
        r = lane(2.2)
        r[(ANG > math.radians(-2.5)) & (ANG < math.radians(2.5))] = np.inf
        p_off = car_params()
        self.assertFalse(p_off.unknown_ahead_slow)
        self.assertGreater(F.ftg_step(r, ANGLE_MIN, INC, p_off).speed, p_off.v_min + 0.05)   # 0.495: turn cap only

    def test_ftg_desired_ignores_it(self):
        r = lane(2.2)
        r[(ANG > math.radians(-2.5)) & (ANG < math.radians(2.5))] = np.inf
        a = F.ftg_desired(ANG, r, car_params(unknown_ahead_slow=True))[0]
        b = F.ftg_desired(ANG, r, car_params())[0]
        self.assertEqual(a, b)

    def test_yaml_values(self):
        import yaml
        car = yaml.safe_load((ROOT / "config/behavior/ftg_car.yaml").read_text())["ftg"]["ros__parameters"]
        sim = yaml.safe_load((ROOT / "config/behavior/ftg_sim.yaml").read_text())["ftg"]["ros__parameters"]
        self.assertIs(car["unknown_ahead_slow"], True)
        self.assertIs(sim["unknown_ahead_slow"], False)
