#!/usr/bin/env python3
"""Offline tests for drive_gate core (S0.3). No ROS required."""
import pathlib
import sys
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools/behavior"))
from drive_gate_core import FORWARD, SILENT, STOP, DriveGate, GateParams  # noqa: E402

AUTO = [0, 0, 0, 0, 1, 0]       # button 4 held
MANUAL = [0, 0, 0, 0, 0, 1]     # button 5 held
BOTH = [0, 0, 0, 0, 1, 1]
NONE = [0, 0, 0, 0, 0, 0]


class DriveGateTest(unittest.TestCase):
    def gate(self, **kw):
        return DriveGate(GateParams(**kw))

    def test_nothing_received_is_silent(self):
        self.assertEqual(self.gate().step(0.0)[0], SILENT)

    def test_forward_when_button_held_and_cmd_fresh(self):
        g = self.gate()
        g.on_joy(0.0, AUTO)
        g.on_cmd(0.0, 0.8, 0.05)
        self.assertEqual(g.step(0.05), (FORWARD, (0.8, 0.05)))

    def test_clamps_speed_and_steer(self):
        g = self.gate(max_speed=1.0, max_steer=0.10)
        g.on_joy(0.0, AUTO)
        g.on_cmd(0.0, 3.0, -0.4)
        self.assertEqual(g.step(0.0), (FORWARD, (1.0, -0.10)))

    def test_no_reverse_from_autonomy(self):
        g = self.gate()
        g.on_joy(0.0, AUTO)
        g.on_cmd(0.0, -0.5, 0.0)
        self.assertEqual(g.step(0.0)[1][0], 0.0)

    def test_button_not_held_never_forwards(self):
        g = self.gate()
        g.on_joy(0.0, NONE)
        g.on_cmd(0.0, 0.8, 0.0)
        self.assertEqual(g.step(0.05)[0], SILENT)

    def test_stale_cmd_stops_then_silent(self):
        """Planner dies while button held: stop for 0.3 s, then silent."""
        g = self.gate()
        g.on_joy(0.0, AUTO)
        g.on_cmd(0.0, 0.8, 0.0)
        self.assertEqual(g.step(0.1)[0], FORWARD)
        g.on_joy(0.3, AUTO)                      # button still held
        self.assertEqual(g.step(0.31), (STOP, (0.0, 0.0)))   # cmd is 0.31 s old
        self.assertEqual(g.step(0.5)[0], STOP)
        self.assertEqual(g.step(0.62)[0], SILENT)

    def test_release_button_stops(self):
        g = self.gate()
        g.on_joy(0.0, AUTO)
        g.on_cmd(0.0, 0.8, 0.0)
        g.step(0.0)
        g.on_joy(0.05, NONE)
        g.on_cmd(0.05, 0.8, 0.0)
        self.assertEqual(g.step(0.06)[0], STOP)

    def test_joystick_lost_stops(self):
        """Joystick messages stop arriving (disconnected): treated as released."""
        g = self.gate()
        g.on_joy(0.0, AUTO)
        for k in range(10):
            g.on_cmd(k * 0.05, 0.8, 0.0)
        self.assertEqual(g.step(0.2)[0], FORWARD)
        g.on_cmd(0.30, 0.8, 0.0)
        self.assertEqual(g.step(0.30)[0], STOP)  # joy is 0.30 s old > 0.25

    def test_manual_wins(self):
        g = self.gate()
        g.on_joy(0.0, BOTH)
        g.on_cmd(0.0, 0.8, 0.0)
        self.assertEqual(g.step(0.0)[0], SILENT)

    def test_manual_takeover_during_autonomy_is_silent_not_stop(self):
        g = self.gate()
        g.on_joy(0.0, AUTO)
        g.on_cmd(0.0, 0.8, 0.0)
        g.step(0.0)
        g.on_joy(0.05, MANUAL)
        self.assertEqual(g.step(0.05)[0], SILENT)
        self.assertEqual(g.step(0.10)[0], SILENT)

    def test_reengage_after_stop(self):
        g = self.gate()
        g.on_joy(0.0, AUTO)
        g.on_cmd(0.0, 0.8, 0.0)
        g.step(0.0)
        g.on_joy(0.05, NONE)
        self.assertEqual(g.step(0.05)[0], STOP)
        g.on_joy(1.0, AUTO)
        g.on_cmd(1.0, 0.6, 0.0)
        self.assertEqual(g.step(1.0), (FORWARD, (0.6, 0.0)))

    def test_short_buttons_array(self):
        g = self.gate(auto_button=7)
        g.on_joy(0.0, AUTO)                      # only 6 buttons
        g.on_cmd(0.0, 0.8, 0.0)
        self.assertEqual(g.step(0.0)[0], SILENT)


if __name__ == "__main__":
    unittest.main()
