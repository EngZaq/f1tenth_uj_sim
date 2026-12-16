#!/usr/bin/env python3
"""Contract between our Follow-the-Gap and the team's car driver (P7b, 7 Dec). No ROS required.

On the car our FTG runs inside the team's reactive_driver.py as mode:=ftg, calling a VENDORED copy of
tools/behavior/ftg_core.py (EngZaq/f1tenth_uj, tools/real_car_tests/ftg_core.py). These tests check, against a
local clone of the car repo:
  1. the vendored copy is byte-identical to ours (no silent drift between sim and car);
  2. reactive_driver.py accepts mode ftg and names its source (FTG_CORE_SOURCE);
  3. our FTG through the team's Driver.decide(): straight in a 1.1 m corridor with 0 / 1 / 3 silent beams -> ~0,
     the team's swept-path check passes, no stop; a wall 0.9 m ahead latches.

Run:   F1TENTH_CAR_REPO=~/f1tenth_uj python3 -m pytest -q tests/behavior/test_car_contract.py
Without F1TENTH_CAR_REPO (or with a car branch that has no mode ftg yet) every test is SKIPPED, not failed.
"""
import importlib
import math
import os
import pathlib
import sys
import unittest

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[2]
OURS = ROOT / "tools/behavior/ftg_core.py"
CAR = pathlib.Path(os.environ.get("F1TENTH_CAR_REPO", "")).expanduser() if os.environ.get("F1TENTH_CAR_REPO") else None
CAR_COPY = CAR / "tools/real_car_tests/ftg_core.py" if CAR else None
CAR_DRIVER = CAR / "tools/real_car_tests/reactive_driver.py" if CAR else None


def _skip_reason():
    if CAR is None:
        return "F1TENTH_CAR_REPO not set (path to a clone of EngZaq/f1tenth_uj)"
    if not CAR_DRIVER.is_file():
        return f"no reactive_driver.py under {CAR}"
    if not CAR_COPY.is_file():
        return f"car branch has no mode ftg yet ({CAR_COPY} missing)"
    return None


SKIP = _skip_reason()


def load_team_driver():
    """Import the team's reactive_driver.py (and through it the vendored ftg_core and the mux's guard)."""
    d = str(CAR_DRIVER.parent)
    if d not in sys.path:
        sys.path.insert(0, d)
    for name in ("reactive_driver", "ftg_core"):      # our tools/behavior/ftg_core may be imported already
        sys.modules.pop(name, None)
    rd = importlib.import_module("reactive_driver")
    return rd


@unittest.skipIf(SKIP is not None, SKIP or "")
class VendoredCopyTest(unittest.TestCase):
    def test_copy_is_byte_identical(self):
        self.assertEqual(OURS.read_bytes(), CAR_COPY.read_bytes(),
                         "car repo ftg_core.py differs from ours: copy tools/behavior/ftg_core.py over it "
                         "and update FTG_CORE_SOURCE in reactive_driver.py")

    def test_driver_names_its_source(self):
        text = CAR_DRIVER.read_text()
        self.assertIn("FTG_CORE_SOURCE", text)
        self.assertIn("'ftg'", text)

    def test_source_line_matches_our_file(self):
        """FTG_CORE_SOURCE carries the sha256 (first 12 hex) of the copied file, so anyone can check it."""
        import hashlib
        import re
        m = re.search(r"FTG_CORE_SOURCE = '.*sha256 ([0-9a-f]{12})'", CAR_DRIVER.read_text())
        if m is None:
            self.skipTest("older car patch without a sha256 in FTG_CORE_SOURCE")
        self.assertEqual(m.group(1), hashlib.sha256(OURS.read_bytes()).hexdigest()[:12],
                         "update FTG_CORE_SOURCE in reactive_driver.py after copying ftg_core.py")


@unittest.skipIf(SKIP is not None, SKIP or "")
class TeamDriverFtgTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rd = load_team_driver()
        W = 1.1
        cls.W = W
        cls.corr = np.array(cls.rd.poly([(-2.0, W / 2), (10.0, W / 2)]) + cls.rd.poly([(-2.0, -W / 2), (10.0, -W / 2)])
                            + cls.rd.poly([(10.0, -W / 2), (10.0, W / 2)]))

    @classmethod
    def tearDownClass(cls):
        for name in ("reactive_driver", "ftg_core"):
            sys.modules.pop(name, None)

    def scan(self, segs, silent=0):
        sc = self.rd.raycast(segs, (0.0, 0.0, 0.0))
        a = sc.angle_min + sc.angle_increment * np.arange(len(sc.ranges))
        i = int(np.argmin(np.abs(a)))
        r = list(sc.ranges)
        r[i:i + silent] = [math.inf] * silent
        sc.ranges = r
        return sc

    def test_mode_ftg_accepted(self):
        self.assertEqual(self.rd.validate(dict(mode="ftg")).mode, "ftg")

    def test_straight_with_silent_beams(self):
        for k in (0, 1, 3):
            o = self.rd.Driver(dict(mode="ftg")).decide(self.scan(self.corr, k), 0.0, "AUTO_ACTIVE")
            with self.subTest(silent=k):
                self.assertLess(abs(o["steer"]), 0.03)
                self.assertEqual(o["selection"], "GUARD_PASS")
                self.assertIsNone(o["stop"])
                self.assertEqual(o["info"]["reason"], "FTG")

    def test_wall_ahead_latches(self):
        rd, W = self.rd, self.W
        dead = np.vstack([self.corr, np.array(rd.poly([(rd.LIDAR_X_M + 0.9, -W / 2), (rd.LIDAR_X_M + 0.9, W / 2)]))])
        d = rd.Driver(dict(mode="ftg"))
        o = d.decide(self.scan(dead), 1.0, "AUTO_ACTIVE")
        self.assertIn(o["latch"], ("DEAD_END", "NO_GAP"))
        self.assertEqual(o["speed"], 0.0)

    def test_no_speed_outside_auto(self):
        o = self.rd.Driver(dict(mode="ftg")).decide(self.scan(self.corr), 0.0, "AUTO_READY")
        self.assertEqual(o["speed"], 0.0)


if __name__ == "__main__":
    unittest.main()


# ---------------------------------------------------------------- behaviour driver (S8, 9 Dec)
BEHAVIOR_FILES = ("behavior_core.py", "behavior_driver_core.py", "follow_core.py", "frenet_core.py",
                  "local_planner_core.py", "obstacle_detector_core.py", "planner_driver_core.py",
                  "map_core.py", "tracker_core.py", "motion_core.py")      # 16 Dec: + map, tracker, moving layer
CAR_BEH = CAR / "tools/real_car_tests/behavior_driver.py" if CAR else None


@unittest.skipIf(CAR is None or CAR_BEH is None or not CAR_BEH.is_file(),
                 "F1TENTH_CAR_REPO not set, or the car branch has no behavior_driver.py yet")
class BehaviorVendoredTest(unittest.TestCase):
    """tools/real_car_tests/behavior/*.py must be byte-identical to ours, and BEHAVIOR_SOURCES must name them."""

    def test_copies_identical_and_named(self):
        import hashlib
        import re
        text = CAR_BEH.read_text()
        for name in BEHAVIOR_FILES:
            ours = (ROOT / "tools/behavior" / name).read_bytes()
            car = (CAR / "tools/real_car_tests/behavior" / name).read_bytes()
            self.assertEqual(ours, car, f"car copy of {name} differs: copy ours over it, update BEHAVIOR_SOURCES")
            m = re.search(r"'%s': '([0-9a-f]{12})'" % re.escape(name), text)
            self.assertIsNotNone(m, f"BEHAVIOR_SOURCES has no line for {name}")
            self.assertEqual(m.group(1), hashlib.sha256(ours).hexdigest()[:12], f"BEHAVIOR_SOURCES hash of {name}")

    def test_supervisor_knows_the_driver(self):
        sup = (CAR / "tools/real_car_tests/auto_supervisor.py").read_text()
        self.assertIn("behavior=dict(status='/behavior_driver/status', node='behavior_driver'", sup)
