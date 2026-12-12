"""11 Dec: map filter, per-side lane room and per-side steering limits (Moatasem's review of ahmad/behavior and the
real bags). Synthetic maps; no ROS."""
import math
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tools' / 'behavior'))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from frenet_core import _build  # noqa: E402
from local_planner_core import PlannerParams, feasible, make_candidates, plan  # noqa: E402
from map_core import OccGrid, lane_room, load_map, on_map_wall, room_ahead  # noqa: E402
from planner_driver_core import PlanDriver, PlanDriverParams, planner_params  # noqa: E402
from test_planner_driver_core import FakeTracker, make_path, passing_select, scan_of, straight_path  # noqa: E402


def corridor_grid(left=0.8, right=1.2, x0=-2.0, x1=14.0, res=0.05):
    """walls at y = +left and y = -right along x in [x0, x1]"""
    ox, oy = x0, -right - 0.5
    rows, cols = int((left + right + 1.0) / res) + 1, int((x1 - x0) / res) + 1
    occ = np.zeros((rows, cols), bool)
    for yw in (left, -right):
        occ[int(math.floor((yw - oy) / res)), :] = True
    return OccGrid(occ, res, ox, oy)


def segs(h, boxes, length=12.0):
    out = [(-1.0, -h, length, -h), (-1.0, h, length, h), (-1.0, -h, -1.0, h), (length, -h, length, h)]
    for bx, by, b in boxes:
        c = [(bx - b, by - b), (bx + b, by - b), (bx + b, by + b), (bx - b, by + b)]
        out += [(*c[i], *c[(i + 1) % 4]) for i in range(4)]
    return np.array(out)


class MapCore(unittest.TestCase):
    def test_load_map_pgm_yaml(self):
        with tempfile.TemporaryDirectory() as d:
            img = np.full((4, 6), 254, np.uint8)
            img[0, 0] = 0                                  # top-left pixel occupied = highest row in y
            (Path(d) / 'm.pgm').write_bytes(b'P5\n# c\n6 4\n255\n' + img.tobytes())
            (Path(d) / 'm.yaml').write_text('image: m.pgm\nresolution: 0.5\norigin: [-1.0, -2.0, 0.0]\n'
                                            'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
            g = load_map(Path(d) / 'm.yaml')
            self.assertEqual(g.occ.shape, (4, 6))
            self.assertTrue(g.occ[3, 0]) and self.assertEqual(int(g.occ.sum()), 1)
            self.assertTrue(g.occupied(-0.9, -2.0 + 3 * 0.5 + 0.1)[()])
            self.assertFalse(g.occupied(0.1, -1.9)[()])

    def test_on_map_wall(self):
        g = corridor_grid()
        hit = on_map_wall(g, [3.0, 3.0, 3.0], [0.72, 0.0, -1.05], [0.06, 0.12, 0.06], tol=0.10)
        self.assertEqual(hit.tolist(), [True, False, True])

    def test_lane_room_per_side(self):
        g = corridor_grid(left=0.8, right=1.2)
        L, R = lane_room(g, straight_path())
        self.assertTrue(np.all(np.abs(L[40:200] - 0.8) <= 0.05), L[40:60])
        self.assertTrue(np.all(np.abs(R[40:200] - 1.2) <= 0.05), R[40:60])
        p = straight_path()
        L2 = L.copy()
        L2[100] = 0.3
        self.assertAlmostEqual(room_ahead(p, L2, R, p.s[90], 1.0)[0], 0.3)
        self.assertGreater(room_ahead(p, L2, R, p.s[110], 1.0)[0], 0.7)


class PerSide(unittest.TestCase):
    def test_offsets_per_side_room(self):
        p = PlanDriverParams(wall_margin=0.13)
        offs = planner_params(p, left=0.6, right=1.2).offsets
        # left: 0.6 - 0.155 - 0.13 = 0.315 ; right: 1.2 - 0.285 = 0.915
        self.assertEqual(offs, (-0.6, -0.45, -0.3, -0.15, 0.0, 0.15, 0.3))
        self.assertEqual(planner_params(p, left=0.2, right=0.2).offsets, (0.0,))

    def test_feasible_per_side(self):
        p = straight_path()
        c = make_candidates(p, 0.0, 0.0, np.array([0.5, -0.5]), 2.0, 1.0)
        both_ok, peak = feasible(c, 10.0)
        self.assertTrue(both_ok.all())
        k = float(peak.max())
        ok = feasible(c, k * 1.01, 0.0, kappa_max_right=k * 1.01)[0]
        self.assertTrue(ok.all())
        tight = feasible(c, 10.0, 0.0, kappa_max_right=k * 0.5)[0]   # right limit tight: both shifts turn right
        self.assertFalse(tight.any())                              # once, so neither passes
        self.assertEqual(feasible(c, k * 1.01)[0].tolist(), ok.tolist())

    def test_plan_uses_per_side_limits(self):
        p = straight_path()
        free = plan(p, 0.0, 0.0, 0.0, [], [], [], PlannerParams())
        self.assertEqual(free.offset, 0.0)
        none = plan(p, 0.0, 0.3, 0.0, [], [], [], PlannerParams(kappa_max_left=0.01, kappa_max_right=0.01))
        self.assertLess(none.index, 0)                             # 0.3 m back to the line needs a turn


class MapFilter(unittest.TestCase):
    def _drv(self, wall_map):
        p = PlanDriverParams(speed_mps=0.5, v_avoid=0.4, lane_half=1.0, wall_map=wall_map)
        return PlanDriver(straight_path(), p, FakeTracker(), make_path, passing_select)

    def test_wall_piece_dropped_box_kept(self):
        g = corridor_grid(left=0.8, right=0.8)
        world = segs(0.8, [(3.0, 0.66, 0.05), (4.0, 0.0, 0.125)])   # wall piece 0.09 m off the wall
        sc = scan_of(world, (0.0, 0.0, 0.0))
        for wm, want in ((None, 2), (g, 1)):
            d = self._drv(wm)
            d.update_boxes(sc, (0.0, 0.0, 0.0), 0.0)
            s, dd, r = d.update_boxes(sc, (0.0, 0.0, 0.0), 0.05)
            self.assertEqual(s.size, want, (wm is None, s, dd))
        self.assertGreaterEqual(d.n_on_wall, 1)
        self.assertAlmostEqual(float(dd[0]), 0.0, delta=0.1)


if __name__ == '__main__':
    unittest.main()
