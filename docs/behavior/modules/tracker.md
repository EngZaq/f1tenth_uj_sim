Report: 3.7.4 · Req: M2 (moving objects), task 2.1

# Moving-object tracker: constant-velocity Kalman filter

Code: `tools/behavior/tracker_core.py` (NumPy, no ROS) · tests `tests/behavior/test_tracker_core.py` · stage: workspace ✔, sim –, bag –, car –

Input each scan: box-detector centres in the **map** frame (so the car's own motion is not read as object motion) + the scan time. Output: tracks with id, position, velocity, their 1-sigma uncertainty, hits, confirmed.

| Function | What it does | Why this way |
|---|---|---|
| F20 `merge_close(points, 0.35)` | detections closer than 0.35 m (chained) become their centroid; NaN rows dropped | a person's two legs or a box split by a silent beam must be one object |
| F21 `KalmanCV` | state [x, y, vx, vy]; predict with white-acceleration noise `q_accel` 0.3 m/s², update with position noise `r_pos` 0.04 m | constant velocity: boxes on a string and walking people change speed slowly; a CA model doubles the velocity noise for the 1.5 s prediction |
| F22 `associate(pred, dets, 0.4)` | gated nearest neighbour, closest pairs first, each used once | a handful of objects: greedy global NN is enough and easy to check |
| F23 `Tracker.step(t, dets)` | predict → merge → associate → update / start / drop; confirmed after 3 hits; tentative dropped at the first miss; confirmed dropped after 0.5 s unseen | one stray detection never makes a track; a box hidden for a moment keeps its id |

## Accuracy (16 Dec, 100–150 seeds, 30 Hz)
| Detector noise | 0.3 m/s object, velocity error (95 %) after 0.5 s / 1.0 s | Still box, speed (95 %) after 1 s | Box that stops: speed < 0.1 m/s after |
|---|---|---|---|
| 2 cm | 0.059 / 0.029 m/s | 0.029 m/s | ~0.7 s |
| 4 cm | 0.118 / 0.058 m/s | 0.058 m/s | ~0.7 s |

The original target "within 0.05 m/s after 0.5 s" cannot be met by any filter: 15 points over 0.5 s with 2 cm noise leave ~0.036 m/s of spread. Target changed to **after 1.0 s** (2 cm noise). `q_accel` 0.3 chosen from 0.2 / 0.3 / 0.5 / 1.0: 0.2 is no more accurate and slower to see a stop; 0.5–1.0 react faster but read noisier speeds.

## Tests: 25 passed
Bad parameters refused; merge (empty, one point, NaN / inf, two legs, chain, exactly at the distance); association (empty, gate, one-to-one, closest first); Kalman (dt 0 / negative change nothing, predict moves and grows P, P symmetric positive after 200 steps); tracker (still box, 0.3 m/s after 1 s at 2 and 4 cm noise, rough after 0.5 s, box that stops, crossing direction, two legs = one track, a stray never confirmed, confirmed after 3 hits, 0.3 s occlusion keeps the id and 1 s drops it, two objects keep their ids, a far jump starts a new track, time going back / NaN refused, NaN detections ignored, empty scans).

Next: 2.2 classify (same direction / crossing / oncoming, Frenet) + 1.5 s prediction; then the tracker on the 15 / 16 Dec bags (still boxes must read ~0 m/s).
