"""Sim test worlds (M0 task 0.1): the worlds are what they claim to be."""
import math
import os
import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools" / "behavior"))
import sim_worlds as S  # noqa: E402
from car_copy_core import raycast, start_pose  # noqa: E402


def lane_width_at(spec, i):
    """Distance between the two walls measured along the normal at centreline point i (raycast both ways)."""
    p, q = spec.centre[i], spec.centre[(i + 1) % len(spec.centre)]
    th = math.atan2(q[1] - p[1], q[0] - p[0])
    r = raycast(spec.walls, (p[0], p[1], th), lidar_x=0.0)
    a = -math.pi + 2 * math.pi / r.size * np.arange(r.size)
    left = r[int(np.argmin(np.abs(a - math.pi / 2)))]
    right = r[int(np.argmin(np.abs(a + math.pi / 2)))]
    return left, right


class WorldSetTest(unittest.TestCase):
    def test_names_and_lanes(self):
        ws = S.world_set()
        self.assertEqual([w.lane for w in ws], [1.1, 1.5, 2.0, 2.5, 2.0, 2.5])
        self.assertEqual(len({w.name for w in ws}), len(ws))

    def test_lane_width_is_right(self):
        for spec in S.world_set()[:4]:
            for frac in (0.0, 0.25, 0.5):
                left, right = lane_width_at(spec, int(frac * len(spec.centre)))
                with self.subTest(world=spec.name, frac=frac):
                    self.assertAlmostEqual(left, spec.lane / 2, delta=0.03)
                    self.assertAlmostEqual(right, spec.lane / 2, delta=0.03)

    def test_counter_clockwise(self):
        for spec in S.world_set():
            x, y = spec.centre[:, 0], spec.centre[:, 1]
            area = 0.5 * np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y)
            self.assertGreater(area, 0.0, spec.name)          # positive signed area = counter-clockwise

    def test_island_on_the_left(self):
        spec = S.world_set()[2]
        left, right = lane_width_at(spec, 0)
        cx, cy = spec.centre.mean(axis=0)
        x, y, th = start_pose(spec.centre)
        to_centre = math.atan2(cy - y, cx - x) - th
        self.assertGreater(math.sin(to_centre), 0.5)          # the island centre is on the left of travel

    def test_corners_drivable(self):
        """Centreline corner radius >= the car's tightest turn (0.80 m right lock) for every lane."""
        for lane in (1.1, 1.5, 2.0, 2.5):
            self.assertGreaterEqual(S.ISLAND_R + lane / 2, 0.80 + 0.3)

    def test_pockets_open_the_wall(self):
        room = S.world_set()[5]
        i = int(0.15 * len(room.centre))                      # inside the first pocket
        left, right = lane_width_at(room, i)
        self.assertAlmostEqual(left, room.lane / 2, delta=0.03)
        self.assertAlmostEqual(right, room.lane / 2 + 1.2, delta=0.05)
        j = int(0.40 * len(room.centre))                      # between the pockets: normal wall
        self.assertAlmostEqual(lane_width_at(room, j)[1], room.lane / 2, delta=0.03)

    def test_boxes_inside_the_lane(self):
        spec = S.world_set()[4]
        self.assertEqual(len(spec.boxes), 2)
        for bx, by in spec.boxes:
            d = np.min(np.hypot(spec.centre[:, 0] - bx, spec.centre[:, 1] - by))
            self.assertLess(d + 0.125, spec.lane / 2)          # the whole box is inside the lane

    def test_wiggle(self):
        t = np.arange(0, 20, 0.05)
        self.assertLess(S.steer_wiggle(0.2 + 0.0 * t), 1e-9)                       # constant turn: no wiggle
        self.assertAlmostEqual(S.steer_wiggle(0.1 * np.sin(2 * math.pi * 1.0 * t)), 0.1 / math.sqrt(2), delta=0.01)
        self.assertLess(S.steer_wiggle(0.1 * t / 20), 0.005)                       # slow ramp: no wiggle
        self.assertTrue(math.isnan(S.steer_wiggle([0.1] * 10)))                    # too short
        self.assertTrue(math.isnan(S.steer_wiggle([])))


CAR = os.environ.get("F1TENTH_CAR_REPO")


@unittest.skipIf(not CAR or not Path(CAR).expanduser().exists(), "F1TENTH_CAR_REPO not set")
class ClosedLoopTest(unittest.TestCase):
    def test_ftg_laps_the_narrow_lane(self):
        from car_copy_run import team_code
        Driver, guard, gate, _ = team_code(CAR)
        r = S.run_world(S.world_set()[0], Driver, guard, gate, S.SETTINGS["base (13 Dec)"], v=0.5)
        self.assertEqual(r["outcome"], "DONE", r)
        self.assertGreater(r["wall_m"], 0.05)


if __name__ == "__main__":
    unittest.main()
