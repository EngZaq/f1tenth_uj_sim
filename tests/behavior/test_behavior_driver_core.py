"""Tests for the behaviour driver on the car contract (F16c, S8). Team-code tests skip without F1TENTH_CAR_REPO."""
import os
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tools' / 'behavior'))
from behavior_driver_core import BehaviorDriver, BehaviorDriverParams, PoseLimits, pose_ok  # noqa: E402

SCAN = SimpleNamespace(ranges=[1.0] * 10)


class FakePlanner:
    """state per call from a script: 'FOLLOW', 'AVOID', 'BLOCKED' or 'NOPOSE' (when pose is None)."""

    def __init__(self, script=lambda t: 'FOLLOW'):
        self.script = script
        self.got_pose = []

    def step(self, scan, pose_at_scan, pose, v, now, mux_mode='AUTO_ACTIVE', mux_fresh=True):
        self.got_pose.append(pose is not None)
        if pose is None:
            return dict(publish=False, reason='NO_POSE', speed=0.0, steer=0.0, latch=None, state='STOP')
        st = self.script(now)
        if st == 'XTE':
            return dict(publish=False, reason='XTE_TOO_LARGE', speed=0.0, steer=0.0, latch=None, state='STOP')
        if st == 'BLOCKED':
            return dict(publish=True, speed=0.0, steer=0.0, latch=None, state='BLOCKED', reason='BLOCKED', d=0.0)
        return dict(publish=True, speed=0.5, steer=0.1, latch=None, state=st, offset=0.3 if st == 'AVOID' else 0.0,
                    d=0.0)


class FakeFtg:
    def decide(self, scan, now, mux_mode=None, mux_fresh=True):
        return dict(speed=0.4, steer=-0.2, latch=None, stop=None, selection='GUARD_PASS')


def run(bd, T, dt=0.05, amcl=lambda t: (0.05, 1.0, 0.1), scan_age=lambda t: 0.0):
    out = []
    t = 0.0
    while t < T:
        sxy, syaw, age = amcl(t)
        out.append((round(t, 2), bd.step(SCAN, t - scan_age(t), (0, 0, 0), (0, 0, 0), 0.5, t,
                                         std_xy=sxy, std_yaw_deg=syaw, amcl_age=age)))
        t += dt
    return out


class PoseOk(unittest.TestCase):
    def test_limits(self):
        self.assertEqual(pose_ok((0, 0, 0), 0.05, 0.05, 1.0, 0.1, 0.5), (True, None))
        self.assertEqual(pose_ok(None, 0.0, 0.05, 1.0, 0.1, 0.5)[1], 'NO_POSE')
        self.assertEqual(pose_ok((0, 0, 0), 0.25, 0.05, 1.0, 0.1, 0.5)[1], 'POSE_STALE')
        self.assertEqual(pose_ok((0, 0, 0), 0.05, 0.21, 1.0, 0.1, 0.5)[1], 'AMCL_COVARIANCE_TOO_LARGE')
        self.assertEqual(pose_ok((0, 0, 0), 0.05, 0.05, 10.5, 0.1, 0.5)[1], 'AMCL_COVARIANCE_TOO_LARGE')
        self.assertEqual(pose_ok((0, 0, 0), 0.05, 0.05, 1.0, 1.5, 0.5)[1], 'AMCL_STALE')
        self.assertEqual(pose_ok((0, 0, 0), 0.05, 0.05, 1.0, 1.5, 0.0), (True, None))     # old AMCL, standing
        self.assertEqual(pose_ok((0, 0, 0), 0.05, None, None, None, 0.5), (True, None))   # TF pose (sim)

    def test_team_values(self):
        lim = PoseLimits()
        self.assertEqual((lim.max_xy_std_m, lim.max_yaw_std_deg, lim.max_amcl_age_s, lim.max_pose_age_s),
                         (0.20, 10.0, 1.0, 0.2))

    def test_bad_obstacle_action(self):
        with self.assertRaises(ValueError):
            BehaviorDriverParams(obstacle_action='swerve')
        self.assertEqual(BehaviorDriverParams().obstacle_action, 'planner')

    def test_bad_blocked_action(self):
        with self.assertRaises(ValueError):
            BehaviorDriverParams(blocked_action='swerve')


class BoxPlanner(FakePlanner):
    """A box on the path from t0 to t1: the planner shifts for it (AVOID, offset 0.3, n_obs 1)."""

    def __init__(self, t0, t1, blocked=False):
        super().__init__()
        self.t0, self.t1, self.blocked = t0, t1, blocked

    def step(self, scan, pose_at_scan, pose, v, now, mux_mode='AUTO_ACTIVE', mux_fresh=True):
        if self.t0 <= now < self.t1:
            if self.blocked:
                return dict(publish=True, speed=0.0, steer=0.0, latch=None, state='BLOCKED', reason='BLOCKED',
                            d=0.0, n_obs=1)
            return dict(publish=True, speed=0.3, steer=0.25, latch=None, state='AVOID', offset=0.3, d=0.0, n_obs=1)
        return dict(publish=True, speed=0.5, steer=0.1, latch=None, state='FOLLOW', offset=0.0, d=0.0, n_obs=0)


class ObstacleToFtg(unittest.TestCase):
    """15 Dec obstacle_action='ftg': map lap with FTG, race on the path, FTG takes over for a box."""

    def test_default_planner_goes_around(self):
        o = dict(run(BehaviorDriver(BoxPlanner(1.0, 3.0), FakeFtg()), 2.0))
        self.assertEqual((o[1.5]['state'], o[1.5]['used'], o[1.5]['steer']), ('AVOID', 'planner', 0.25))

    def test_box_hands_to_ftg_at_once_and_back_after_clear(self):
        bd = BehaviorDriver(BoxPlanner(1.0, 3.0), FakeFtg(), BehaviorDriverParams(obstacle_action='ftg'))
        o = dict(run(bd, 5.0))
        self.assertEqual((o[0.95]['state'], o[0.95]['used']), ('FOLLOW', 'planner'))
        self.assertEqual((o[1.0]['state'], o[1.0]['used'], o[1.0]['steer'], o[1.0]['obstacle']),
                         ('FALLBACK', 'ftg', -0.2, True))
        self.assertEqual(o[3.9]['state'], 'FALLBACK')                     # clear for 0.9 s only
        self.assertEqual((o[4.1]['state'], o[4.1]['used']), ('FOLLOW', 'planner'))

    def test_blocked_by_box_hands_to_ftg_not_stop(self):
        bd = BehaviorDriver(BoxPlanner(1.0, 3.0, blocked=True), FakeFtg(), BehaviorDriverParams(obstacle_action='ftg'))
        o = dict(run(bd, 2.0))
        self.assertEqual((o[1.0]['state'], o[1.0]['used'], o[1.0]['speed']), ('FALLBACK', 'ftg', 0.4))

    def test_offset_without_boxes_is_not_an_obstacle(self):
        """The planner can shift back to the line with no box (car off the line): that is not a box."""
        class OffLine(FakePlanner):
            def step(self, *a, **k):
                return dict(publish=True, speed=0.5, steer=0.1, latch=None, state='AVOID', offset=0.2, d=0.3,
                            n_obs=0)
        o = run(BehaviorDriver(OffLine(), FakeFtg(), BehaviorDriverParams(obstacle_action='ftg')), 1.0)[-1][1]
        self.assertEqual((o['used'], o['obstacle']), ('planner', False))


class Behaviour(unittest.TestCase):
    def test_follow_uses_planner(self):
        o = run(BehaviorDriver(FakePlanner(), FakeFtg()), 1.0)[-1][1]
        self.assertEqual((o['state'], o['source'], o['speed'], o['steer']), ('FOLLOW', 'planner', 0.5, 0.1))

    def test_pose_lost_falls_back_to_ftg_and_comes_back(self):
        bad = lambda t: (0.5, 20.0, 0.1) if 1.0 <= t < 3.0 else (0.05, 1.0, 0.1)   # noqa: E731
        fp = FakePlanner()
        out = run(BehaviorDriver(fp, FakeFtg()), 6.0, amcl=bad)
        at = dict(out)
        self.assertEqual(at[1.2]['state'], 'FOLLOW')             # < 0.3 s lost: no flicker
        self.assertEqual((at[1.5]['state'], at[1.5]['source'], at[1.5]['speed']), ('FALLBACK', 'ftg', 0.4))
        self.assertEqual(at[1.5]['pose_reason'], 'AMCL_COVARIANCE_TOO_LARGE')
        self.assertEqual(at[3.5]['state'], 'FALLBACK')           # good again for 0.5 s: not yet back
        self.assertEqual(at[4.5]['source'], 'planner')            # 1 s good pose and plan -> planner
        self.assertFalse(fp.got_pose[30])                         # the planner never got the bad pose

    def test_bad_pose_bridged_by_ftg_before_fallback(self):
        """Within the 0.3 s hysteresis the planner has no pose: FTG's command goes out, never a straight zero."""
        bad = lambda t: (0.5, 20.0, 0.1) if t >= 1.0 else (0.05, 1.0, 0.1)   # noqa: E731
        at = dict(run(BehaviorDriver(FakePlanner(), FakeFtg()), 2.0, amcl=bad))
        o = at[1.1]
        self.assertEqual((o['state'], o['source'], o['used'], o['bridged']), ('FOLLOW', 'planner', 'ftg', True))
        self.assertEqual((o['speed'], o['steer']), (0.4, -0.2))

    def test_stop_keeps_the_wheels_where_they_are(self):
        blk = lambda t: 'BLOCKED' if t >= 1.0 else 'FOLLOW'   # noqa: E731
        at = dict(run(BehaviorDriver(FakePlanner(blk), FakeFtg()), 2.0))
        self.assertEqual(at[0.9]['steer'], 0.1)
        self.assertEqual((at[1.5]['state'], at[1.5]['used'], at[1.5]['speed'], at[1.5]['steer']),
                         ('STOP', 'none', 0.0, 0.1))

    def test_blocked_stop_waits_then_goes_on(self):
        blk = lambda t: 'BLOCKED' if 1.0 <= t < 6.0 else 'FOLLOW'   # noqa: E731
        at = dict(run(BehaviorDriver(FakePlanner(blk), FakeFtg()), 8.0))
        self.assertEqual((at[1.5]['state'], at[1.5]['speed']), ('STOP', 0.0))
        self.assertEqual(at[5.5]['state'], 'STOP')               # 'stop': never FTG because of a box
        self.assertEqual(at[6.75]['source'], 'planner')           # free 0.5 s -> on

    def test_blocked_ftg_hands_over_after_blocked_time(self):
        blk = lambda t: 'BLOCKED' if t >= 1.0 else 'FOLLOW'   # noqa: E731
        at = dict(run(BehaviorDriver(FakePlanner(blk), FakeFtg(), BehaviorDriverParams(blocked_action='ftg')), 6.0))
        self.assertEqual(at[3.5]['state'], 'STOP')
        self.assertEqual((at[4.5]['state'], at[4.5]['source']), ('FALLBACK', 'ftg'))

    def test_tracker_refusal_hands_over_to_ftg_not_stop(self):
        """Gym S9 (9 Dec): the team Tracker refused (XTE) and the FSM waited in STOP for ever. Now -> FTG."""
        xte = lambda t: 'XTE' if 1.0 <= t < 3.0 else 'FOLLOW'   # noqa: E731
        at = dict(run(BehaviorDriver(FakePlanner(xte), FakeFtg()), 6.0))
        self.assertEqual((at[1.1]['state'], at[1.1]['used']), ('FOLLOW', 'ftg'))         # bridged, not stopped
        self.assertEqual((at[1.5]['state'], at[1.5]['source'], at[1.5]['pose_reason']),
                         ('FALLBACK', 'ftg', 'XTE_TOO_LARGE'))
        self.assertEqual(at[4.5]['source'], 'planner')                                  # back after 1 s good
        self.assertTrue(all(o['speed'] > 0 for _, o in run(BehaviorDriver(FakePlanner(xte), FakeFtg()), 6.0)))

    def test_scan_too_old_stops(self):
        at = dict(run(BehaviorDriver(FakePlanner(), FakeFtg()), 2.0, scan_age=lambda t: 0.3 if t >= 1.0 else 0.0))
        self.assertEqual((at[1.5]['state'], at[1.5]['speed']), ('STOP', 0.0))

    def test_avoid_state(self):
        at = dict(run(BehaviorDriver(FakePlanner(lambda t: 'AVOID'), FakeFtg()), 1.0))
        self.assertEqual(at[0.5]['state'], 'AVOID')


CAR = os.environ.get('F1TENTH_CAR_REPO')


@unittest.skipUnless(CAR and Path(CAR).expanduser().is_dir(), 'needs F1TENTH_CAR_REPO')
class TeamCode(unittest.TestCase):
    """The behaviour driver with the team's Tracker, select, Driver(ftg) and mux guard in the car-copy loop."""

    @classmethod
    def setUpClass(cls):
        import car_copy_run
        _, guard, gate, _ = car_copy_run.team_code(CAR)
        cls.team = (guard, gate)
        cls.ccr = car_copy_run

    def test_box_avoid_and_back(self):
        r, states, _ = self.ccr.behavior_scenario(*self.team, 'box_avoid', v=0.5)
        self.assertEqual(r.outcome, 'DONE')
        self.assertGreater(r.min_box_m, 0.1)
        self.assertEqual([s for _, s in states], ['FOLLOW', 'AVOID', 'RETURN', 'FOLLOW'])


if __name__ == '__main__':
    unittest.main()


# 21 Dec: fallback_action stop (no FTG driving)
def test_fallback_action_refuses_unknown():
    import pytest
    from behavior_driver_core import BehaviorDriverParams
    with pytest.raises(ValueError):
        BehaviorDriverParams(fallback_action='wall')
    assert BehaviorDriverParams().fallback_action == 'ftg'
