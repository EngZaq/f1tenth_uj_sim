Report: 3.7.6 · Req: S1, S2

# drive_gate (S0.3): the only path from autonomy to the motor

Purpose: autonomy commands reach `/drive` only while a person holds the autonomy button, and only if they are fresh. Everything else ends in a stop, never in "keep the last command".
Code: `tools/behavior/drive_gate_core.py` (no ROS) · `tools/behavior/drive_gate_node.py` · tests `tests/behavior/test_drive_gate_core.py` · params `config/behavior/drive_gate_{sim,car}.yaml`
Stage status: unit tests ✔ (laptop 86 passed incl. 12 gate tests) · sim ✔ 2 Dec, tests A–D (`results/drive-gate-sim.md`) · car –

```
/drive_auto (FTG, later behaviour node) ──► drive_gate ──► /drive ──► ackermann_to_vesc ──► VESC
/joy ──────────────────────────────────────┘    joy_teleop (manual, button 5) ──► /drive
```

## Rules (every 20 ms)
1. Manual deadman (button 5) held → gate is **silent**; joy_teleop drives. Manual always wins.
2. Autonomy button (4, team to confirm) held on a joystick message < 0.25 s old **and** autonomy command < 0.2 s old → **forward**, clamped to `max_speed` and `max_steer`, no reverse.
3. Otherwise, if autonomy was forwarding → **stop** (speed 0) for 0.3 s, then silent.

Why: Gym run 3 (1 Dec) showed the danger: after the planner stopped, the simulator kept the last command (0.83 m/s) and the car hit a wall 3.8 s later. A command timeout plus a held button turns every failure (planner crash, joystick lost, button released) into a stop.

## Tests (2 Dec, workspace): 12 passed
nothing received → silent · forward when held and fresh · clamps speed/steer · no reverse · not held → never forwards · stale command → stop 0.3 s → silent · button released → stop · joystick lost → stop · manual wins · manual takeover is silent (no stop fighting the driver) · re-engage after stop · short buttons array.

## Known limit
If **drive_gate itself** dies while forwarding, nothing sends a stop. The last line of defence must be the VESC firmware timeout (motor stops if no command for N ms) and the deadman. To check with the team before the car (S0.3).
