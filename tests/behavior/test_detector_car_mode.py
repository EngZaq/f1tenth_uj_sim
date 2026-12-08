#!/usr/bin/env python3
"""Obstacle detector on LakiBeam scans (P6, review W6). No ROS required.

LakiBeam returns nothing (inf) on many beams even near walls (MEASURED: front +/-20 deg only 76 % valid in the
hall, 23 % in the corridor). The detector used to treat "only silent beams next to a cluster" as open space behind
it, so a patch of wall between silent beams looked like a box standing in free space -> false boxes.
Car: no_return_is_open false -> silent neighbours = "cannot tell" -> the cluster is not reported.
Sim: true (the Gym has no dropouts; behaviour unchanged).
"""
import math
import pathlib
import sys
import unittest

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools/behavior"))
from obstacle_detector_core import DetectorParams, detect  # noqa: E402

N = 1440
INC = math.radians(0.25)
ANGLE_MIN = math.radians(-135.75)
ANG = ANGLE_MIN + np.arange(N) * INC
R_MIN, R_MAX = 0.05, 25.0


def wall(dist):
    """Flat wall `dist` m ahead (beams more than 80 deg off axis see nothing)."""
    c = np.cos(ANG)
    with np.errstate(divide="ignore"):
        return np.where(c > math.cos(math.radians(80)), dist / c, np.inf)


def add_box(r, dist, half_width, y0=0.0):
    r = r.copy()
    lat = dist * np.tan(ANG) - y0
    on = (np.cos(ANG) > 0) & (np.abs(lat) <= half_width)
    r[on] = dist / np.cos(ANG[on])
    return r


def patchy(r, lo_deg, hi_deg, silent=10, valid=10):
    """Inside [lo, hi] deg: repeating runs of `silent` no-return beams and `valid` beams (LakiBeam-like)."""
    r = r.copy()
    idx = np.flatnonzero((ANG >= math.radians(lo_deg)) & (ANG <= math.radians(hi_deg)))
    for k, i in enumerate(idx):
        if (k % (silent + valid)) < silent:
            r[i] = np.inf
    return r


CAR = DetectorParams(max_detect_range=4.0, no_return_is_open=False)
SIM = DetectorParams()


def boxes(r, p):
    return detect(r, ANGLE_MIN, INC, R_MIN, R_MAX, p)[0]


class PatchyWallTest(unittest.TestCase):
    def test_sim_rule_shows_the_bug(self):
        """Documents why the fix exists: patchy wall 1.5 m ahead -> false boxes with the sim rule."""
        self.assertGreaterEqual(len(boxes(patchy(wall(1.5), -40, 40), SIM)), 1)

    def test_car_rule_no_false_boxes(self):
        for d in (1.0, 1.5, 2.5, 3.5):
            for silent, valid in ((10, 10), (6, 12), (20, 8)):
                with self.subTest(dist=d, silent=silent, valid=valid):
                    self.assertEqual(boxes(patchy(wall(d), -40, 40, silent, valid), CAR), [])


class CarRuleStillSeesBoxesTest(unittest.TestCase):
    def test_box_in_front_of_wall(self):
        obs = boxes(add_box(wall(3.0), 1.5, 0.15), CAR)
        self.assertEqual(len(obs), 1)
        self.assertLess(abs(obs[0].y), 0.05)
        self.assertTrue(1.5 < obs[0].x < 1.75)

    def test_box_left_of_centre(self):
        obs = boxes(add_box(wall(3.0), 1.2, 0.12, y0=0.3), CAR)
        self.assertEqual(len(obs), 1)
        self.assertGreater(obs[0].y, 0.15)

    def test_box_with_a_short_silent_gap_beside_it(self):
        """3 silent beams between the box edge and the wall: the search walks past them and finds the wall."""
        r = add_box(wall(3.0), 1.5, 0.15)
        on = np.flatnonzero(np.abs(r - 1.5 / np.cos(ANG)) < 1e-6)
        r[on[-1] + 1:on[-1] + 4] = np.inf
        r[on[0] - 3:on[0]] = np.inf
        self.assertEqual(len(boxes(r, CAR)), 1)

    def test_box_with_only_silence_beside_it_is_not_reported(self):
        """Known limit (decision 009): a box with nothing measurable behind it on either side cannot be told from
        a wall patch on the car. The sim rule reports it."""
        r = np.full(N, np.inf)
        r = add_box(r, 1.5, 0.15)
        self.assertEqual(boxes(r, CAR), [])
        self.assertEqual(len(boxes(r, SIM)), 1)


class YamlTest(unittest.TestCase):
    def load(self, name):
        import yaml
        return yaml.safe_load((ROOT / "config/behavior" / name).read_text())["obstacle_detector"]["ros__parameters"]

    def test_values(self):
        self.assertIs(self.load("obstacle_detector_car.yaml")["no_return_is_open"], False)
        self.assertIs(self.load("obstacle_detector_sim.yaml")["no_return_is_open"], True)

    def test_every_param_in_both_files(self):
        from dataclasses import fields
        for f in ("obstacle_detector_car.yaml", "obstacle_detector_sim.yaml"):
            y = self.load(f)
            for fld in fields(DetectorParams):
                self.assertIn(fld.name, y, (f, fld.name))


if __name__ == "__main__":
    unittest.main()
