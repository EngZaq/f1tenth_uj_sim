"""Tests for tools/behavior/tracker_core.py (M2, task 2.1)."""
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'tools' / 'behavior'))
from tracker_core import KalmanCV, Tracker, TrackerParams, associate, merge_close  # noqa: E402

HZ = 30.0


def feed(tr, n, pos_fn, t0=0.0, noise=0.02, seed=0, all_tracks=False):
    """Step the tracker n scans at 30 Hz with detections from pos_fn(t) -> (K, 2); returns the last output."""
    rng = np.random.default_rng(seed)
    out = None
    for k in range(n):
        t = t0 + k / HZ
        p = np.asarray(pos_fn(t), float).reshape(-1, 2)
        out = tr.step(t, p + rng.normal(0, noise, p.shape), all_tracks=all_tracks)
    return out


class Params(unittest.TestCase):
    def test_bad_values_refused(self):
        for bad in (dict(gate_m=0), dict(r_pos=-1), dict(q_accel=float('nan')), dict(confirm_hits=0),
                    dict(confirm_hits=1.5), dict(drop_s=float('inf'))):
            with self.assertRaises(ValueError, msg=bad):
                TrackerParams(**bad)


class Merge(unittest.TestCase):
    def test_empty_one_nan(self):
        self.assertEqual(merge_close(np.zeros((0, 2)), 0.35).shape, (0, 2))
        np.testing.assert_allclose(merge_close([[1, 2]], 0.35), [[1, 2]])
        np.testing.assert_allclose(merge_close([[1, 2], [np.nan, 0], [np.inf, 1]], 0.35), [[1, 2]])

    def test_two_legs_one_object(self):
        np.testing.assert_allclose(merge_close([[1.0, 0.0], [1.0, 0.25]], 0.35), [[1.0, 0.125]])

    def test_far_points_stay_apart_and_chain_merges(self):
        self.assertEqual(len(merge_close([[0, 0], [1, 0]], 0.35)), 2)
        np.testing.assert_allclose(merge_close([[0, 0], [0.3, 0], [0.6, 0]], 0.35), [[0.3, 0]])   # chained

    def test_edge_exactly_at_dist_is_not_merged(self):
        self.assertEqual(len(merge_close([[0, 0], [0.35, 0]], 0.35)), 2)


class Associate(unittest.TestCase):
    def test_empty(self):
        self.assertEqual(associate(np.zeros((0, 2)), [[0, 0]], 0.4), [])
        self.assertEqual(associate([[0, 0]], np.zeros((0, 2)), 0.4), [])

    def test_gate_and_one_to_one(self):
        self.assertEqual(associate([[0, 0]], [[0.5, 0]], 0.4), [])                 # outside the gate
        self.assertEqual(associate([[0, 0]], [[0.3, 0], [0.1, 0]], 0.4), [(0, 1)])  # nearest wins, once
        self.assertEqual(sorted(associate([[0, 0], [1, 0]], [[0.95, 0], [0.05, 0]], 0.4)), [(0, 1), (1, 0)])

    def test_greedy_takes_closest_pair_first(self):
        # track 0 is near both, track 1 only near det 1: det 0 -> track 0 (0.05), det 1 -> track 1 (0.2)
        self.assertEqual(sorted(associate([[0, 0], [0.5, 0]], [[0.05, 0], [0.3, 0]], 0.4)), [(0, 0), (1, 1)])


class Kalman(unittest.TestCase):
    def test_predict_dt_zero_and_negative_change_nothing(self):
        kf = KalmanCV([1, 2], TrackerParams())
        kf.x[2:] = [0.3, 0.0]
        x0, P0 = kf.x.copy(), kf.P.copy()
        kf.predict(0.0)
        kf.predict(-1.0)
        np.testing.assert_allclose(kf.x, x0)
        np.testing.assert_allclose(kf.P, P0)

    def test_predict_moves_and_grows_uncertainty(self):
        kf = KalmanCV([0, 0], TrackerParams())
        kf.x[2:] = [0.3, -0.1]
        p0 = kf.P[0, 0]
        kf.predict(0.5)
        np.testing.assert_allclose(kf.x[:2], [0.15, -0.05])
        self.assertGreater(kf.P[0, 0], p0)

    def test_covariance_stays_symmetric_positive(self):
        kf = KalmanCV([0, 0], TrackerParams())
        for k in range(200):
            kf.predict(1 / HZ)
            kf.update([0.01 * k, 0.0])
        np.testing.assert_allclose(kf.P, kf.P.T)
        self.assertTrue(np.all(np.linalg.eigvalsh(kf.P) > 0))


class TrackerBehaviour(unittest.TestCase):
    def test_static_box_reads_under_5_cm_per_s(self):
        """95 % of 100 seeds, 2 cm detector noise, 1 s of scans."""
        v = [feed(Tracker(), 31, lambda t: [[2.0, 1.0]], seed=k)[0]['speed'] for k in range(100)]
        self.assertLess(np.percentile(v, 95), 0.05)

    def test_moving_box_speed_within_5_cm_per_s_after_one_second(self):
        """95 % of 100 seeds, 0.3 m/s, 1 s of scans: velocity vector error < 0.05 m/s with 2 cm detector noise
        (measured 0.029), < 0.07 with 4 cm (measured 0.058: the noise, not the filter, sets this)."""
        for noise, lim in ((0.02, 0.05), (0.04, 0.07)):
            err = []
            for k in range(100):
                o = feed(Tracker(), 31, lambda t: [[1.0 + 0.3 * t, 0.5]], noise=noise, seed=k)[0]
                err.append(np.hypot(o['vx'] - 0.3, o['vy']))
            self.assertLess(np.percentile(err, 95), lim, noise)

    def test_moving_box_rough_speed_after_half_a_second(self):
        """Already usable for the class after 0.5 s: within 0.1 m/s (95 %), 2 cm noise."""
        err = [abs(feed(Tracker(), 16, lambda t: [[1.0 + 0.3 * t, 0.5]], seed=k)[0]['vx'] - 0.3) for k in range(100)]
        self.assertLess(np.percentile(err, 95), 0.1)

    def test_box_that_stops_reads_slow_within_one_second(self):
        tr = Tracker()
        rng = np.random.default_rng(3)
        for k in range(60):
            t = k / HZ
            tr.step(t, [[1.0 + 0.3 * t + rng.normal(0, 0.02), rng.normal(0, 0.02)]])
        for k in range(60, 91):
            o = tr.step(k / HZ, [[1.6 + rng.normal(0, 0.02), rng.normal(0, 0.02)]])
        self.assertLess(o[0]['speed'], 0.1)

    def test_crossing_box_direction(self):
        out = feed(Tracker(), 45, lambda t: [[2.0, -0.6 + 0.4 * t]])               # across the lane
        self.assertLess(abs(out[0]['vy'] - 0.4), 0.05)
        self.assertLess(abs(out[0]['vx']), 0.05)

    def test_two_legs_give_one_track(self):
        out = feed(Tracker(), 30, lambda t: [[1.5 + 0.5 * t, 0.0], [1.5 + 0.5 * t, 0.22]])
        self.assertEqual(len(out), 1)
        self.assertAlmostEqual(out[0]['y'], 0.11, delta=0.03)

    def test_one_stray_detection_never_confirmed(self):
        tr = Tracker()
        tr.step(0.0, [[3.0, 3.0]])
        self.assertEqual(tr.step(1 / HZ, np.zeros((0, 2))), [])
        self.assertEqual(tr.step(2 / HZ, np.zeros((0, 2)), all_tracks=True), [])  # tentative dropped at first miss

    def test_confirmed_after_three_hits(self):
        tr = Tracker()
        self.assertEqual(tr.step(0.0, [[1, 1]]), [])
        self.assertEqual(tr.step(1 / HZ, [[1, 1]]), [])
        self.assertEqual(len(tr.step(2 / HZ, [[1, 1]])), 1)

    def test_short_occlusion_keeps_id_long_one_drops(self):
        tr = Tracker()
        first = feed(tr, 30, lambda t: [[1.0 + 0.3 * t, 0.0]])
        tid = first[0]['id']
        t = 30 / HZ
        for k in range(9):                                                         # 0.3 s hidden
            mid = tr.step(t + k / HZ, np.zeros((0, 2)))
        self.assertEqual([o['id'] for o in mid], [tid])                           # kept, on its prediction
        back = tr.step(t + 9 / HZ, [[1.0 + 0.3 * (t + 9 / HZ), 0.0]])
        self.assertEqual([o['id'] for o in back], [tid])                          # same id when it comes back
        for k in range(10, 40):                                                    # 1 s hidden
            gone = tr.step(t + k / HZ, np.zeros((0, 2)))
        self.assertEqual(gone, [])

    def test_two_objects_keep_their_ids(self):
        tr = Tracker()
        out = feed(tr, 60, lambda t: [[1.0 + 0.3 * t, 0.0], [3.0 - 0.2 * t, 1.0]])
        self.assertEqual(len(out), 2)
        by_id = {o['id']: o for o in out}
        a, b = sorted(by_id)
        self.assertLess(abs(by_id[a]['vx'] - 0.3), 0.05)
        self.assertLess(abs(by_id[b]['vx'] + 0.2), 0.05)

    def test_far_jump_starts_a_new_track(self):
        tr = Tracker()
        feed(tr, 10, lambda t: [[0.0, 0.0]])
        out = tr.step(10 / HZ, [[2.0, 0.0]], all_tracks=True)
        self.assertEqual(len(out), 2)                                             # old one kept (confirmed), new one

    def test_time_back_and_nan_time_refused(self):
        tr = Tracker()
        tr.step(1.0, [[0, 0]])
        with self.assertRaises(ValueError):
            tr.step(0.5, [[0, 0]])
        with self.assertRaises(ValueError):
            tr.step(float('nan'), [[0, 0]])

    def test_nan_detections_ignored(self):
        out = feed(Tracker(), 10, lambda t: [[1.0, 1.0], [np.nan, 0.0]], noise=0.0)
        self.assertEqual(len(out), 1)

    def test_empty_every_scan(self):
        self.assertEqual(feed(Tracker(), 10, lambda t: np.zeros((0, 2))), [])


if __name__ == '__main__':
    unittest.main()
