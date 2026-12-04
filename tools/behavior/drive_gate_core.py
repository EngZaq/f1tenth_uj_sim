#!/usr/bin/env python3
"""drive_gate core (S0.3): decides what reaches /drive. No ROS, unit-tested.

Rules, checked every tick (50 Hz in the node), in this order:
  1. MANUAL wins: manual deadman (joy_teleop's button) held -> SILENT
     (joy_teleop drives /drive itself; the gate must not fight it).
  2. AUTONOMY only while the autonomy button is held on a FRESH joystick message
     (joystick message younger than joy_timeout) AND the autonomy command is fresh
     (younger than cmd_timeout) -> FORWARD the command, clamped to the car limits.
  3. Otherwise, if autonomy was active, send STOP for stop_burst seconds, then go
     SILENT. A planner that dies, a joystick that disconnects, or a released
     button all end in a stop, never in "keep the last command"
     (Gym run 3, 1 Dec: the last command was kept after Ctrl-C and the car hit a wall).
"""
from dataclasses import dataclass

FORWARD, STOP, SILENT = "forward", "stop", "silent"


@dataclass
class GateParams:
    auto_button: int = 4          # joystick button that must be HELD for autonomy (team to confirm)
    manual_button: int = 5        # joy_teleop deadman (car repo joy_teleop.yaml)
    cmd_timeout: float = 0.2      # s, autonomy command older than this is ignored
    joy_timeout: float = 0.25     # s, joystick message older than this = button released
    stop_burst: float = 0.3       # s, how long STOP is sent after autonomy ends
    max_speed: float = 1.0        # m/s, clamp
    max_steer: float = 0.10       # rad, clamp (car limit until S0.4)


class DriveGate:
    def __init__(self, p: GateParams):
        self.p = p
        self.joy_t = None          # time of last joystick message
        self.buttons = ()
        self.cmd_t = None          # time of last autonomy command
        self.cmd = (0.0, 0.0)      # (speed, steer)
        self.active = False        # autonomy was forwarding
        self.stop_until = None

    def on_joy(self, t, buttons):
        self.joy_t, self.buttons = t, tuple(buttons)

    def on_cmd(self, t, speed, steer):
        self.cmd_t, self.cmd = t, (float(speed), float(steer))

    def _held(self, i, t):
        return (self.joy_t is not None and t - self.joy_t <= self.p.joy_timeout
                and 0 <= i < len(self.buttons) and bool(self.buttons[i]))

    def step(self, t):
        """Returns (action, (speed, steer)). (speed, steer) only matters for FORWARD/STOP."""
        p = self.p
        if self._held(p.manual_button, t):
            self.active, self.stop_until = False, None
            return SILENT, (0.0, 0.0)
        fresh = self.cmd_t is not None and t - self.cmd_t <= p.cmd_timeout
        if self._held(p.auto_button, t) and fresh:
            self.active, self.stop_until = True, None
            v = min(max(self.cmd[0], 0.0), p.max_speed)          # no reverse from autonomy
            d = min(max(self.cmd[1], -p.max_steer), p.max_steer)
            return FORWARD, (v, d)
        if self.active:                                          # autonomy just ended
            self.active, self.stop_until = False, t + p.stop_burst
        if self.stop_until is not None and t <= self.stop_until:
            return STOP, (0.0, 0.0)
        self.stop_until = None
        return SILENT, (0.0, 0.0)
