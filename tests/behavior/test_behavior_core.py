#!/usr/bin/env python3
"""Offline tests for the behaviour state machine (F16): one test per transition. No ROS."""
import pathlib
import sys
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools/behavior"))
from behavior_core import (AVOID, FALLBACK, FOLLOW, RETURN, STOP,  # noqa: E402
                           BehaviorFSM, Inputs, parse_status, pick_command)

DT = 0.05   # 20 Hz


def ok(t, **kw):
    base = dict(t=t, scan_ok=True, pose_ok=True, plan_ok=True, offset=0.0, d=0.0)
    base.update(kw)
    return Inputs(**base)


def run(fsm, t0, secs, **kw):
    """Feed the same inputs for `secs` seconds from t0; return (state, source, t_end)."""
    n = int(round(secs / DT))
    out = None
    for i in range(n):
        out = fsm.step(ok(t0 + i * DT, **kw))
    return out[0], out[1], t0 + n * DT


class PlannerModesTest(unittest.TestCase):
    def test_starts_in_follow_with_planner(self):
        self.assertEqual(BehaviorFSM().step(ok(0.0)), (FOLLOW, "planner"))

    def test_follow_to_avoid_on_offset(self):
        f = BehaviorFSM()
        self.assertEqual(f.step(ok(0.0, offset=-0.45)), (AVOID, "planner"))

    def test_avoid_to_return_when_box_passed_off_line(self):
        f = BehaviorFSM()
        f.step(ok(0.0, offset=0.45, d=0.4))
        self.assertEqual(f.step(ok(0.05, offset=0.0, d=0.4))[0], RETURN)

    def test_avoid_to_follow_when_box_passed_on_line(self):
        f = BehaviorFSM()
        f.step(ok(0.0, offset=0.45, d=0.05))
        self.assertEqual(f.step(ok(0.05, offset=0.0, d=0.05))[0], FOLLOW)

    def test_return_to_follow_on_line(self):
        f = BehaviorFSM()
        f.step(ok(0.0, offset=0.45, d=0.4))
        f.step(ok(0.05, d=0.4))
        self.assertEqual(f.step(ok(0.10, d=0.25))[0], RETURN)
        self.assertEqual(f.step(ok(0.15, d=0.08))[0], FOLLOW)

    def test_return_to_avoid_on_next_box(self):
        f = BehaviorFSM()
        f.step(ok(0.0, offset=0.45, d=0.4))
        f.step(ok(0.05, d=0.4))
        self.assertEqual(f.step(ok(0.10, offset=-0.3, d=0.3))[0], AVOID)


class StopTest(unittest.TestCase):
    def test_follow_to_stop_when_no_free_path(self):
        self.assertEqual(BehaviorFSM().step(ok(0.0, plan_ok=False)), (STOP, "none"))

    def test_stop_waits_clear_time_before_driving(self):
        f = BehaviorFSM()
        f.step(ok(0.0, plan_ok=False))
        st, _, t = run(f, 0.05, 0.40)                       # 0.40 s free < 0.5 s
        self.assertEqual(st, STOP)
        st, src, _ = run(f, t, 0.20)
        self.assertEqual((st, src), (FOLLOW, "planner"))

    def test_stop_clear_timer_resets_on_flicker(self):
        f = BehaviorFSM()
        f.step(ok(0.0, plan_ok=False))
        _, _, t = run(f, 0.05, 0.40)
        f.step(ok(t, plan_ok=False))                       # one blocked message
        st, _, _ = run(f, t + DT, 0.40)
        self.assertEqual(st, STOP)

    def test_stop_resumes_into_avoid(self):
        f = BehaviorFSM()
        f.step(ok(0.0, plan_ok=False))
        st, _, _ = run(f, 0.05, 0.6, offset=0.3)
        self.assertEqual(st, AVOID)

    def test_stop_to_fallback_when_blocked_too_long(self):
        f = BehaviorFSM()
        st, _, _ = run(f, 0.0, 2.9, plan_ok=False)
        self.assertEqual(st, STOP)
        st, src, _ = run(f, 2.9, 0.2, plan_ok=False)
        self.assertEqual((st, src), (FALLBACK, "ftg"))

    def test_no_scan_stops_from_every_state(self):
        for setup in ({}, {"offset": 0.4}, {"pose_ok": False}):
            f = BehaviorFSM()
            run(f, 0.0, 0.5, **setup)                     # FOLLOW / AVOID / FALLBACK
            self.assertEqual(f.step(ok(0.5, scan_ok=False, **setup)), (STOP, "none"), setup)

    def test_scan_back_resumes_after_clear_time(self):
        f = BehaviorFSM()
        f.step(ok(0.0, scan_ok=False))
        st, _, _ = run(f, 0.05, 0.6)
        self.assertEqual(st, FOLLOW)


class FallbackTest(unittest.TestCase):
    def test_pose_lost_goes_fallback_after_hold(self):
        f = BehaviorFSM()
        st, _, t = run(f, 0.0, 0.25, pose_ok=False, plan_ok=False)
        self.assertEqual(st, FOLLOW)                        # < 0.3 s: no change yet, no STOP either
        st, src, _ = run(f, t, 0.10, pose_ok=False, plan_ok=False)
        self.assertEqual((st, src), (FALLBACK, "ftg"))

    def test_single_lost_pose_message_does_not_switch(self):
        f = BehaviorFSM()
        f.step(ok(0.0, pose_ok=False, plan_ok=False))
        st, _, _ = run(f, DT, 1.0)
        self.assertEqual(st, FOLLOW)

    def test_pose_lost_from_avoid_and_stop(self):
        f = BehaviorFSM()
        f.step(ok(0.0, offset=0.4))
        st, _, _ = run(f, 0.05, 0.4, pose_ok=False, plan_ok=False)
        self.assertEqual(st, FALLBACK)
        f = BehaviorFSM()
        f.step(ok(0.0, plan_ok=False))
        st, _, _ = run(f, 0.05, 0.4, pose_ok=False, plan_ok=False)
        self.assertEqual(st, FALLBACK)

    def test_fallback_back_after_one_second_of_good_pose(self):
        f = BehaviorFSM()
        run(f, 0.0, 0.5, pose_ok=False, plan_ok=False)
        st, _, t = run(f, 0.5, 0.9, d=0.05)                # 0.9 s < 1.0 s
        self.assertEqual(st, FALLBACK)
        st, src, _ = run(f, t, 0.2, d=0.05)
        self.assertEqual((st, src), (FOLLOW, "planner"))

    def test_fallback_back_into_return_when_off_line(self):
        f = BehaviorFSM()
        run(f, 0.0, 0.5, pose_ok=False, plan_ok=False)
        st, _, _ = run(f, 0.5, 1.2, d=0.2)
        self.assertEqual(st, RETURN)

    def test_fallback_stays_when_far_from_line(self):
        f = BehaviorFSM()
        run(f, 0.0, 0.5, pose_ok=False, plan_ok=False)
        st, _, _ = run(f, 0.5, 3.0, d=0.5)                 # > back_max_d 0.30
        self.assertEqual(st, FALLBACK)

    def test_fallback_stays_while_planner_blocked(self):
        f = BehaviorFSM()
        run(f, 0.0, 0.5, pose_ok=False, plan_ok=False)
        st, _, _ = run(f, 0.5, 3.0, plan_ok=False)
        self.assertEqual(st, FALLBACK)

    def test_fallback_pose_flicker_resets_timer(self):
        f = BehaviorFSM()
        run(f, 0.0, 0.5, pose_ok=False, plan_ok=False)
        _, _, t = run(f, 0.5, 0.8)
        f.step(ok(t, pose_ok=False, plan_ok=False))         # one bad message
        st, _, _ = run(f, t + DT, 0.8)
        self.assertEqual(st, FALLBACK)


class ObstacleToFtgTest(unittest.TestCase):
    """15 Dec, obstacle_to_ftg: a box on the path hands the car to FTG at once; back after 1 s clear + near line."""

    def fsm(self, on=True):
        from behavior_core import FsmParams
        return BehaviorFSM(FsmParams(obstacle_to_ftg=on), 0.0)

    def test_off_by_default_box_means_avoid(self):
        f = BehaviorFSM()
        self.assertEqual(run(f, 0.0, 0.5, obstacle=True, offset=0.3)[:2], (AVOID, "planner"))

    def test_box_goes_ftg_at_once_from_follow_avoid_return_stop(self):
        for start in (FOLLOW, AVOID, RETURN, STOP):
            f = self.fsm()
            f.state = start
            self.assertEqual(f.step(ok(1.0, obstacle=True, offset=0.3))[:2], (FALLBACK, "ftg"), start)
            self.assertEqual(f.log[-1][3], "obstacle -> ftg")

    def test_stays_ftg_while_box_on_path(self):
        f = self.fsm()
        f.step(ok(0.0, obstacle=True))
        self.assertEqual(run(f, 0.05, 5.0, obstacle=True)[:2], (FALLBACK, "ftg"))

    def test_back_to_planner_after_one_second_clear_and_near_line(self):
        f = self.fsm()
        f.step(ok(0.0, obstacle=True))
        self.assertEqual(run(f, 0.05, 0.9, d=0.05)[0], FALLBACK)          # clear 0.9 s: still FTG
        self.assertEqual(run(f, 0.95, 0.2, d=0.05)[:2], (FOLLOW, "planner"))

    def test_back_into_return_when_off_line_but_within_back_max_d(self):
        f = self.fsm()
        f.step(ok(0.0, obstacle=True))
        self.assertEqual(run(f, 0.05, 1.2, d=0.2)[0], RETURN)

    def test_stays_ftg_when_far_from_line(self):
        f = self.fsm()
        f.step(ok(0.0, obstacle=True))
        self.assertEqual(run(f, 0.05, 3.0, d=0.5)[0], FALLBACK)

    def test_box_flicker_resets_the_back_timer(self):
        f = self.fsm()
        f.step(ok(0.0, obstacle=True))
        run(f, 0.05, 0.8)
        f.step(ok(0.85, obstacle=True))
        self.assertEqual(run(f, 0.9, 0.9)[0], FALLBACK)                    # 0.9 s after the flicker
        self.assertEqual(run(f, 1.8, 0.3)[0], FOLLOW)

    def test_no_scan_still_stops(self):
        f = self.fsm()
        f.step(ok(0.0, obstacle=True))
        self.assertEqual(f.step(ok(0.05, scan_ok=False, obstacle=True))[:2], (STOP, "none"))


class LogTest(unittest.TestCase):
    def test_transitions_are_logged_with_reason(self):
        f = BehaviorFSM()
        f.step(ok(0.0, offset=0.4, d=0.3))
        f.step(ok(0.05, d=0.3))
        f.step(ok(0.10, d=0.0))
        self.assertEqual([(a, b) for _, a, b, _ in f.log],
                         [(FOLLOW, AVOID), (AVOID, RETURN), (RETURN, FOLLOW)])
        self.assertEqual(f.log[0][3], "box ahead")


class ParseStatusTest(unittest.TestCase):
    def test_follow_and_avoid(self):
        u = parse_status("AVOID s=12.30 d=+0.21 offset=-0.45 L=3 free=7 n_obs=1 steer=-0.120 v=0.60")
        self.assertEqual(u, dict(pose_ok=True, plan_ok=True, offset=-0.45, d=0.21))
        self.assertTrue(parse_status("FOLLOW s=1.00 d=-0.02 offset=+0.00")["plan_ok"])

    def test_stop_reasons(self):
        self.assertEqual(parse_status("STOP NO_POSE"), dict(pose_ok=False, plan_ok=False, offset=0.0, d=0.0))
        u = parse_status("STOP BLOCKED s=9.00 d=+0.05 n_obs=2")
        self.assertEqual((u["pose_ok"], u["plan_ok"], u["d"]), (True, False, 0.05))
        u = parse_status("STOP NO_OBSTACLE_MSG")
        self.assertEqual((u["pose_ok"], u["plan_ok"]), (True, False))

    def test_garbage_is_not_ok(self):
        for t in ("", None, "HELLO", "FOLLOW d=abc"):
            u = parse_status(t)
            if t == "FOLLOW d=abc":
                self.assertEqual(u["d"], 0.0)
            else:
                self.assertEqual((u["pose_ok"], u["plan_ok"]), (False, False), t)


class PickCommandTest(unittest.TestCase):
    def test_fresh_source_is_forwarded(self):
        self.assertEqual(pick_command("planner", 0.05, None, 0.2), "planner")
        self.assertEqual(pick_command("ftg", None, 0.05, 0.2), "ftg")

    def test_stale_or_missing_is_zero(self):
        self.assertEqual(pick_command("planner", 0.3, 0.01, 0.2), "zero")   # never the other driver
        self.assertEqual(pick_command("ftg", 0.01, None, 0.2), "zero")
        self.assertEqual(pick_command("none", 0.01, 0.01, 0.2), "zero")


class BehaviorParamFileTest(unittest.TestCase):
    def load(self, name):
        import yaml
        return yaml.safe_load((ROOT / "config/behavior" / name).read_text())["behavior"]["ros__parameters"]

    def test_same_keys_and_floats(self):
        a, b = self.load("behavior_sim.yaml"), self.load("behavior_car.yaml")
        self.assertEqual(set(a), set(b))
        for k, v in a.items():
            if not k.endswith("topic"):
                self.assertIsInstance(v, float, k)

    def test_car_is_shadow_and_drivers_have_own_topics(self):
        p = self.load("behavior_car.yaml")
        self.assertEqual(p["drive_topic"], "/drive_shadow")
        self.assertNotIn(p["planner_cmd_topic"], ("/drive", "/drive_shadow", "/exploration/drive"))
        self.assertNotIn(p["ftg_cmd_topic"], ("/drive", "/drive_shadow", "/exploration/drive"))


if __name__ == "__main__":
    unittest.main()
