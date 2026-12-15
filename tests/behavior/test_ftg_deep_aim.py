"""FTG deep aim (15 Dec, wide-lane fix). Default off must change nothing."""
import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools" / "behavior"))
import ftg_core as F  # noqa: E402

CAR = dict(no_return_free=False, fill_unknown_max=6, steer_mode="pursuit", lidar_x=0.215, wheelbase=0.26,
           max_steer=0.349, pursuit_max_dist=0.6, min_free=1.0)


def lane_scan(left, right, far=10.0):
    """Straight lane, car heading along it: left wall `left` m away, right wall `right` m away."""
    a = np.radians(np.arange(-135.0, 135.0, 0.25))
    s = np.sin(a)
    with np.errstate(divide="ignore"):
        r = np.where(s > 1e-9, left / s, np.where(s < -1e-9, right / -s, np.inf))
    r = np.where(np.cos(a) > 0, np.minimum(r, far / np.maximum(np.cos(a), 1e-9)), r)
    return a, r


class DeepAimTest(unittest.TestCase):
    def test_default_is_off(self):
        self.assertEqual(F.FtgParams().aim_deep_frac, 0.0)

    def test_off_changes_nothing(self):
        rng = np.random.default_rng(0)
        p = F.FtgParams(**CAR)
        for _ in range(200):
            a, r = lane_scan(rng.uniform(0.4, 2.5), rng.uniform(0.4, 2.5))
            r = r * rng.uniform(0.97, 1.03, r.size)
            pl = F._plan(r, a[0], a[1] - a[0], p)
            if pl is None or pl[3] is None:
                continue
            _, _, _, gap, aim, _ = pl
            self.assertEqual(aim, F.aim_index(pl[0], gap[0], gap[1], p.aim_mode, p.aim_tol))

    def test_deep_index_picks_the_deep_run(self):
        r = np.array([1.2, 1.3, 1.4, 1.5, 3.0, 3.0, 3.0, 1.6, 1.5])
        self.assertEqual(F.deep_aim_index(r, 0, 8, 0.7), 5)
        self.assertEqual(F.aim_index(r, 0, 8, "centre"), 4)

    def test_wide_lane_aims_down_the_lane(self):
        """2.2 m lane, car 0.6 m from the right wall: the centre aim is pulled to the open left side,
        the deep aim is closer to straight ahead (26.5 -> 16.5 deg with a 3 m cap, 5.2 deg without a cap)."""
        a, r = lane_scan(1.6, 0.6)
        off = F.ftg_desired(a, r, F.FtgParams(**CAR))[1]["aim_deg"]
        on3 = F.ftg_desired(a, r, F.FtgParams(**CAR, aim_deep_frac=0.7, max_range=3.0))[1]["aim_deg"]
        on10 = F.ftg_desired(a, r, F.FtgParams(**CAR, aim_deep_frac=0.7))[1]["aim_deg"]
        self.assertGreater(abs(off), 20.0)
        self.assertLess(abs(on3), abs(off) - 8.0)
        self.assertLess(abs(on10), 8.0)

    def test_narrow_lane_still_centred(self):
        a, r = lane_scan(0.55, 0.55)
        st, info = F.ftg_desired(a, r, F.FtgParams(**CAR, aim_deep_frac=0.7, max_range=3.0))
        self.assertLess(abs(st), 0.03)


if __name__ == "__main__":
    unittest.main()
