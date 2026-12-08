#!/usr/bin/env python3
"""F7c (S5, 9 Dec): our Frenet path loader reads the team's race_path.py output. No ROS required.

Team format (EngZaq/f1tenth_uj tools/real_car_tests/race_path.py write_outputs): CSV header `x,y,yaw,s,curvature`,
map frame, closed loop, the first point is NOT repeated, 5 cm spacing. On the car this file
(final/path/path_20261205.csv) is the global path; our Frenet frame, planner and FSM must run on it.
The last class runs the team's real build_path (needs F1TENTH_CAR_REPO, skipped otherwise).
"""
import csv
import math
import os
import pathlib
import sys
import tempfile
import unittest

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools/behavior"))
import frenet_core as FC  # noqa: E402

CAR = os.environ.get("F1TENTH_CAR_REPO")
RACE_PATH = pathlib.Path(CAR).expanduser() / "tools/real_car_tests/race_path.py" if CAR else None


def stadium(hx=2.0, r=1.25, ds=0.05):
    """Closed stadium (two straights 2*hx, two half circles r), counter-clockwise, points every ds, no repeat."""
    L = 4 * hx + 2 * math.pi * r
    s = np.arange(0.0, L, ds)
    x, y, yaw, k = (np.empty_like(s) for _ in range(4))
    for i, si in enumerate(s):
        if si < 2 * hx:                                           # bottom straight, +x
            x[i], y[i], yaw[i], k[i] = -hx + si, -r, 0.0, 0.0
        elif si < 2 * hx + math.pi * r:                           # right half circle
            a = (si - 2 * hx) / r - math.pi / 2
            x[i], y[i], yaw[i], k[i] = hx + r * math.cos(a), r * math.sin(a), a + math.pi / 2, 1 / r
        elif si < 4 * hx + math.pi * r:                           # top straight, -x
            x[i], y[i], yaw[i], k[i] = hx - (si - 2 * hx - math.pi * r), r, math.pi, 0.0
        else:                                                     # left half circle
            a = (si - 4 * hx - math.pi * r) / r + math.pi / 2
            x[i], y[i], yaw[i], k[i] = -hx + r * math.cos(a), r * math.sin(a), a + math.pi / 2, 1 / r
    return x, y, np.arctan2(np.sin(yaw), np.cos(yaw)), s, k, L


def write_team_csv(path, x, y, yaw, s, k):
    """Exactly the team's writer: header + 4 / 5 decimals."""
    with open(path, "w", newline="") as fp:
        w = csv.writer(fp)
        w.writerow(["x", "y", "yaw", "s", "curvature"])
        for i in range(len(x)):
            w.writerow(["%.4f" % x[i], "%.4f" % y[i], "%.5f" % yaw[i], "%.4f" % s[i], "%.5f" % k[i]])


class TeamFormatTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.f = pathlib.Path(self.tmp.name) / "path_test.csv"
        self.x, self.y, self.yaw, self.s, self.k, self.L = stadium()
        write_team_csv(self.f, self.x, self.y, self.yaw, self.s, self.k)

    def tearDown(self):
        self.tmp.cleanup()

    def test_loads_closed_with_the_right_length(self):
        p = FC.load_path(self.f)
        self.assertTrue(p.closed)
        self.assertEqual(p.x.size, self.x.size)
        self.assertAlmostEqual(p.length, self.L, delta=0.01)

    def test_no_speed_in_the_file(self):
        self.assertTrue(np.isnan(FC.load_path(self.f).speed).all())

    def test_heading_matches_the_team_yaw(self):
        p = FC.load_path(self.f)
        err = np.abs(np.arctan2(np.sin(p.h - self.yaw), np.cos(p.h - self.yaw)))
        self.assertLess(float(err.max()), 0.03)          # 5 cm chords on R 1.25 m: < 0.02 rad expected

    def test_frenet_round_trip_on_the_team_path(self):
        p = FC.load_path(self.f)
        rng = np.random.default_rng(3)
        s0 = rng.uniform(0, p.length, 50)
        d0 = rng.uniform(-0.3, 0.3, 50)
        xs, ys = FC.sd_to_xy(p, s0, d0)
        s1, d1 = FC.xy_to_sd(p, xs, ys)
        ds = np.abs(np.mod(s1 - s0 + p.length / 2, p.length) - p.length / 2)
        self.assertLess(float(ds.max()), 0.01)
        self.assertLess(float(np.abs(d1 - d0).max()), 0.01)

    def test_closed_even_without_a_short_gap(self):
        """The team file is always a closed loop, even if the last point is far from the first (big lap gap)."""
        n = self.x.size
        cut = n - 30                                          # drop the last 1.5 m of points
        g = pathlib.Path(self.tmp.name) / "path_gap.csv"
        write_team_csv(g, self.x[:cut], self.y[:cut], self.yaw[:cut], self.s[:cut], self.k[:cut])
        self.assertTrue(FC.load_path(g).closed)

    def test_missing_column_rejected(self):
        g = pathlib.Path(self.tmp.name) / "bad.csv"
        g.write_text("x,yaw,s\n0,0,0\n1,0,1\n")
        with self.assertRaises(ValueError):
            FC.load_path(g)

    def test_nan_rejected(self):
        g = pathlib.Path(self.tmp.name) / "nan.csv"
        g.write_text("x,y,yaw,s,curvature\n0,0,0,0,0\nnan,1,0,1,0\n2,0,0,2,0\n")
        with self.assertRaises(ValueError):
            FC.load_path(g)

    def test_old_formats_still_load(self):
        self.assertTrue(FC.load_path(ROOT / "maps/uj_technical_loop_v1_centerline.csv").closed)
        p = FC.load_path(ROOT / "reference/generated/uj_technical_slam_01_registered.csv")
        self.assertTrue(np.isfinite(p.speed).all())


@unittest.skipIf(RACE_PATH is None or not RACE_PATH.is_file(),
                 "F1TENTH_CAR_REPO not set (path to the car repo clone) or no race_path.py there")
class TeamBuildPathTest(unittest.TestCase):
    """The team's real path builder on our sim lap -> our loader (what N2c does in the Gym)."""

    @classmethod
    def setUpClass(cls):
        sys.path.insert(0, str(ROOT / "tools/behavior"))
        import make_team_format_path as M
        cls.M = M
        cls.tmp = tempfile.TemporaryDirectory()
        cls.out = pathlib.Path(cls.tmp.name) / "sim_race_path.csv"
        cls.summary = M.make(pathlib.Path(CAR).expanduser(), ROOT / "maps/uj_technical_loop_v1_centerline.csv",
                             ROOT / "maps/uj_technical_loop_v1.yaml", cls.out, wheelbase=0.33)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()
        sys.modules.pop("race_path", None)

    def test_file_has_the_team_header(self):
        self.assertEqual(self.out.read_text().splitlines()[0], "x,y,yaw,s,curvature")

    def test_loads_and_matches_the_lap(self):
        p = FC.load_path(self.out)
        lap = FC.load_path(ROOT / "maps/uj_technical_loop_v1_centerline.csv")
        self.assertTrue(p.closed)
        self.assertLess(abs(p.length - lap.length) / lap.length, 0.03)
        _, d = FC.xy_to_sd(p, lap.x, lap.y)
        self.assertLess(float(np.abs(d).max()), 0.35)        # the team moves the line at most 0.3 m off the lap

    def test_summary(self):
        self.assertIn("feasible", self.summary)
        self.assertGreater(self.summary["points"], 500)


if __name__ == "__main__":
    unittest.main()
