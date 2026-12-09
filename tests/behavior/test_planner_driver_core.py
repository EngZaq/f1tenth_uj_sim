"""Tests for the planner driver on the car contract (N3c, S7). Team-code tests skip without F1TENTH_CAR_REPO."""
import math
import os
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tools' / 'behavior'))
from car_copy_core import ANGLE_INC, ANGLE_MIN, Box, corridor_world, raycast  # noqa: E402
from frenet_core import _build  # noqa: E402
from planner_driver_core import PlanDriver, PlanDriverParams, planner_params, scan_boxes_to_map  # noqa: E402


def straight_path(length=12.0):
    xs = np.arange(-1.0, length, 0.05)
    return _build(xs, np.zeros_like(xs), np.full(xs.size, np.nan), False)


def scan_of(world_segs, pose):
    r = raycast(world_segs, pose)
    return SimpleNamespace(angle_min=ANGLE_MIN, angle_increment=ANGLE_INC, range_min=0.0, range_max=100.0,
                           ranges=r.tolist())


class FakeTracker:
    def __init__(self):
        self.p = SimpleNamespace(speed_mps=0.3)
        self.path, self.idx = None, None

    def step(self, pose, v, now, mux_mode='AUTO_ACTIVE', mux_fresh=True, **kw):
        active = mux_fresh and mux_mode == 'AUTO_ACTIVE'
        return dict(publish=True, reason=None, speed=self.p.speed_mps if active else 0.0, steer=0.01)


def make_path(x, y, closed=False):
    return dict(x=np.asarray(x), y=np.asarray(y), closed=closed)


def passing_select(scan, speed, d0):
    return d0, 'GUARD_PASS', {'reason': 'SWEEP_CLEAR'}, 1


def dead_select(scan, speed, d0):
    return d0, 'DEAD_END', {'reason': 'MEASURED_OBSTACLE_IN_SWEPT_PATH'}, 30


def driver(lane=1.1, select=passing_select, v=0.5):
    p = PlanDriverParams(speed_mps=v, v_avoid=0.4, lane_half=lane / 2)
    return PlanDriver(straight_path(), p, FakeTracker(), make_path, select)


class Params(unittest.TestCase):
    def test_offsets_limited_to_lane(self):
        self.assertAlmostEqual(PlanDriverParams(lane_half=0.55).max_offset, 0.345)
        self.assertEqual(planner_params(PlanDriverParams(lane_half=0.55)).offsets, (-0.3, -0.15, 0.0, 0.15, 0.3))
        self.assertEqual(len(planner_params(PlanDriverParams(lane_half=1.1)).offsets), 9)

    def test_car_values(self):
        pp = planner_params(PlanDriverParams())
        self.assertEqual((pp.max_steer, pp.wheelbase, pp.half_width), (0.315, 0.26, 0.155))
        self.assertFalse(PlanDriverParams().detector.no_return_is_open)       # car rule (decision 009)


class BoxesToMap(unittest.TestCase):
    def test_box_ahead_in_map_frame(self):
        w = corridor_world(lane=2.2, length=10.0, boxes=[Box(3.0, 0.0)])
        w.update((0.0, 0.0, 0.0))
        x, y, r = scan_boxes_to_map(scan_of(w.segments(), (0.0, 0.0, 0.0)), (0.0, 0.0, 0.0), PlanDriverParams())
        self.assertEqual(x.size, 1)
        self.assertAlmostEqual(x[0], 3.0, delta=0.15)
        self.assertAlmostEqual(y[0], 0.0, delta=0.05)
        self.assertGreater(r[0], 0.07)

    def test_rotated_pose(self):
        """Car at (1, 2) facing +y, box 2 m ahead -> box near (1, 4). Back wall at y 8: with nothing measured behind
        the box the car detector cannot tell a box from a wall patch and reports nothing (decision 009)."""
        segs = Box(1.0, 4.0).segments()
        walls = np.array([(-0.1, 0.0, -0.1, 8.0), (2.1, 0.0, 2.1, 8.0), (-0.1, 8.0, 2.1, 8.0)])
        pose = (1.0, 2.0, math.pi / 2)
        x, y, _ = scan_boxes_to_map(scan_of(np.vstack([walls, segs]), pose), pose, PlanDriverParams())
        self.assertEqual(x.size, 1)
        self.assertAlmostEqual(x[0], 1.0, delta=0.05)
        self.assertAlmostEqual(y[0], 4.0, delta=0.15)

    def test_pose_at_scan_stamp_matters(self):
        """Same scan, the pose 0.05 s later at 0.7 m/s: the box lands 0.035 m further on."""
        w = corridor_world(lane=2.2, length=10.0, boxes=[Box(3.0, 0.0)])
        w.update((0.0, 0.0, 0.0))
        sc = scan_of(w.segments(), (0.0, 0.0, 0.0))
        x0, _, _ = scan_boxes_to_map(sc, (0.0, 0.0, 0.0), PlanDriverParams())
        x1, _, _ = scan_boxes_to_map(sc, (0.035, 0.0, 0.0), PlanDriverParams())
        self.assertAlmostEqual(x1[0] - x0[0], 0.035, places=6)

    def test_no_boxes(self):
        w = corridor_world(lane=1.6, length=10.0)
        x, y, r = scan_boxes_to_map(scan_of(w.segments(), (0.0, 0.0, 0.0)), (0.0, 0.0, 0.0), PlanDriverParams())
        self.assertEqual((x.size, y.size, r.size), (0, 0, 0))


class Driver(unittest.TestCase):
    def test_clear_lane_follows(self):
        d = driver()
        sc = scan_of(corridor_world(lane=1.1, length=12.0).segments(), (0.0, 0.0, 0.0))
        out = d.step(sc, (0, 0, 0), (0, 0, 0), 0.0, 0.0, 'AUTO_ACTIVE')
        self.assertEqual((out['state'], out['selection'], out['offset']), ('FOLLOW', 'GUARD_PASS', 0.0))
        self.assertEqual(out['speed'], 0.5)
        self.assertGreater(len(d.tracker.path['x']), 10)        # the local path went to the tracker

    def test_centred_box_in_narrow_lane_blocks_and_latches(self):
        w = corridor_world(lane=1.1, length=12.0, boxes=[Box(3.0, 0.0)])
        w.update((0.0, 0.0, 0.0))
        sc = scan_of(w.segments(), (0.0, 0.0, 0.0))
        d = driver(lane=1.1)
        outs = [d.step(sc, (0, 0, 0), (0, 0, 0), 0.0, 0.05 * k, 'AUTO_ACTIVE') for k in range(3)]
        self.assertEqual(outs[0]['state'], 'FOLLOW')             # one scan: not confirmed yet
        self.assertEqual((outs[1]['state'], outs[1]['latch'], outs[1]['speed']), ('BLOCKED', 'BLOCKED', 0.0))
        clear = scan_of(corridor_world(lane=1.1, length=12.0).segments(), (0.0, 0.0, 0.0))
        self.assertEqual(d.step(clear, (0, 0, 0), (0, 0, 0), 0.0, 0.2, 'AUTO_ACTIVE')['speed'], 0.0)   # latched
        d.step(clear, (0, 0, 0), (0, 0, 0), 0.0, 5.0, 'READY')                                        # re-arm
        self.assertIsNone(d.latch)

    def test_box_in_wide_lane_avoids(self):
        w = corridor_world(lane=2.2, length=12.0, boxes=[Box(4.0, 0.0)])
        w.update((0.0, 0.0, 0.0))
        sc = scan_of(w.segments(), (0.0, 0.0, 0.0))
        d = driver(lane=2.2)
        d.step(sc, (0, 0, 0), (0, 0, 0), 0.0, 0.0, 'AUTO_ACTIVE')
        out = d.step(sc, (0, 0, 0), (0, 0, 0), 0.0, 0.05, 'AUTO_ACTIVE')
        self.assertEqual(out['state'], 'AVOID')
        self.assertGreaterEqual(abs(out['offset']), 0.45)
        self.assertEqual(out['speed'], 0.4)                       # v_avoid

    def test_dead_end_latches(self):
        d = driver(select=dead_select)
        sc = scan_of(corridor_world(lane=1.1, length=12.0).segments(), (0.0, 0.0, 0.0))
        out = d.step(sc, (0, 0, 0), (0, 0, 0), 0.0, 0.0, 'AUTO_ACTIVE')
        self.assertEqual((out['latch'], out['speed'], out['state']), ('DEAD_END', 0.0, 'STOP'))

    def test_dead_end_without_latch_inside_behaviour_driver(self):
        d = driver(select=dead_select)
        d.p.latch_blocked = False
        sc = scan_of(corridor_world(lane=1.1, length=12.0).segments(), (0.0, 0.0, 0.0))
        out = d.step(sc, (0, 0, 0), (0, 0, 0), 0.0, 0.0, 'AUTO_ACTIVE')
        self.assertEqual((out['state'], out['reason'], out['speed'], out['latch']), ('BLOCKED', 'DEAD_END', 0.0, None))
        self.assertIsNone(d.latch)

    def test_not_auto_no_speed(self):
        d = driver()
        sc = scan_of(corridor_world(lane=1.1, length=12.0).segments(), (0.0, 0.0, 0.0))
        self.assertEqual(d.step(sc, (0, 0, 0), (0, 0, 0), 0.0, 0.0, 'READY')['speed'], 0.0)

    def test_no_pose_does_not_publish(self):
        d = driver()
        sc = scan_of(corridor_world(lane=1.1, length=12.0).segments(), (0.0, 0.0, 0.0))
        out = d.step(sc, (0, 0, 0), None, 0.0, 0.0, 'AUTO_ACTIVE')
        self.assertEqual((out['publish'], out['reason']), (False, 'NO_POSE'))
        self.assertEqual(d.step(None, (0, 0, 0), (0, 0, 0), 0.0, 0.0, 'AUTO_ACTIVE')['reason'], 'NO_SCAN')


CAR = os.environ.get('F1TENTH_CAR_REPO')


@unittest.skipUnless(CAR and Path(CAR).expanduser().is_dir(), 'needs F1TENTH_CAR_REPO')
class TeamCode(unittest.TestCase):
    """With the team's real Tracker, select and mux guard in the car-copy loop."""

    @classmethod
    def setUpClass(cls):
        import car_copy_run
        _, guard, gate, _ = car_copy_run.team_code(CAR)
        cls.team = (guard, gate)
        cls.ccr = car_copy_run

    def test_wide_lane_swerves_without_contact(self):
        r = self.ccr.planner_popup(*self.team, 0.5, 5.0, 2.2)
        self.assertEqual(r.outcome, 'DONE')
        self.assertGreater(r.min_box_m, 0.1)

    def test_narrow_lane_stops_without_contact(self):
        r = self.ccr.planner_popup(*self.team, 0.5, 5.0, 1.1)
        self.assertEqual((r.outcome, r.reason), ('DRIVER_STOP', 'BLOCKED'))


if __name__ == '__main__':
    unittest.main()
