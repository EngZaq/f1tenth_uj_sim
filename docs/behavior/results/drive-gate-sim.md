Report: Ch. 4 · Req: S1, S2

# drive_gate in the Gym simulator: tests A–D (2 Dec 2026)

**Setup.** Gym simulator (`scripts/run_sim.zsh`, no boxes). `drive_gate_node.py` with `config/behavior/drive_gate_sim.yaml` (auto button 4, manual button 5, command timeout 0.2 s, joystick timeout 0.25 s, stop burst 0.3 s). Follow-the-Gap with `-p drive_topic:=/drive_auto`. No real joystick: "button 4 held" = `ros2 topic pub -r 20 /joy sensor_msgs/msg/Joy "{buttons: [0,0,0,0,1,0]}"` running; "released" = that command stopped. Wiring checked with `ros2 topic info /drive -v`: one publisher (`drive_gate`), one subscriber (`bridge`).

**Pass criteria (set before the run).** A: no button → car still. B: button → car drives. C: button released → stop within 0.3 s, then silent. D: planner killed (`pkill -9`) while the button is held → stop, then silent.

## Results (T2 log, ROS time in s)
| Test | Event | Gate log | Result |
|---|---|---|---|
| start | gate started | 13358.53 `silent` | – |
| B | fake joystick started | 13417.19 `forward (speed 0.86, steer -0.113)` | ✔ car drove |
| C | fake joystick stopped (Ctrl-C) | 13877.63 `stop` → 13877.95 `silent` (0.32 s) | ✔ car stopped |
| A | no button, FTG still running and publishing to /drive_auto | `silent` from 13877.95 to 14150.7 (273 s) | ✔ car stayed still |
| B again | fake joystick started | 14150.75 `forward (speed 0.78, steer -0.183)` | ✔ car drove |
| D | `pkill -9 -f ftg_node.py` while button still held (joystick publisher still running, #5102…) | 14340.39 `stop` → 14340.69 `silent` (0.30 s) | ✔ car stopped |

**Verdict: pass** for S0.3 in simulation. The run-3 failure (planner stops, last command kept, car hits the wall) now ends in a stop.

**Found on the way.** At first test A looked like a failure: a fake joystick publisher left over from an earlier start was still running in the background (`_ros2cli_4103`; hidden from `ros2 node list`). The gate behaved correctly ("button held" → forward). Lesson for the car: before an autonomy run, check `ros2 topic info /joy -v` shows only the real joystick driver.

**Still open before the car:** team to confirm the autonomy button number, that the gate is the only autonomy path into `/drive`, and the VESC firmware timeout (the last defence if `drive_gate` itself dies). Repeat A–D on the car with the wheels off the ground.
