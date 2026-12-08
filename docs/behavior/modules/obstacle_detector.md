Report: 3.7.2 · Req: P1–P7 (detector), S3

# Obstacle detector (M2): boxes from one LiDAR scan

Purpose: find boxes (short, free-standing objects) in front of the car from a single scan, so the local planner can go around them. No map needed.
Code: `tools/behavior/obstacle_detector_core.py` (NumPy, no ROS) · node `tools/behavior/obstacle_detector_node.py` (`/scan` → `/obstacles` MarkerArray) · tests: `tools/behavior/test_obstacle_detector.py` (team track, sim scans), `tests/behavior/test_detector_car_mode.py` (LakiBeam geometry)
Stage status: sim ✔ (16 Nov; offline on the team track: 0.1 % false detections, 97 % of boxes found 0.5–3 m ahead) · bag – · shadow – · car –

Pipeline per scan (`detect`): clean → polar to x/y → segment (split where neighbour points are farther apart than `seg_d0 + seg_k · r · Δθ`) → classify (size between `min_size` and `max_size`, at least `min_points`, a depth step of at least `occlusion_margin` on BOTH sides with at least one side farther) → circle around it.

## Changed 9 Dec: neighbours that return nothing (P6, review W6, decision 009)
- `_neighbour_range(..., no_return_is_open)`: when only beams without a return lie within `neighbour_search` beams of a cluster, it returns `+inf` (open space behind, sim) or `None` = cannot tell (car); a cluster with `None` on either side is not reported.
- **Why:** the LakiBeam is silent on many beams that DO hit a wall (MEASURED front ±20°: 76 % valid in the hall, 23 % in the corridor). With the sim rule, a patch of wall between silent runs had "open space" on both sides and passed as a box.
- **Cost (known limit):** a box with nothing measurable behind it on BOTH sides within `neighbour_search` beams is not reported on the car. Boxes in front of a wall, or with short silent gaps beside them, are still found (tested).
- Tests (9 Dec, workspace, LakiBeam 1440 beams / 0.25°): patchy wall (10 silent / 10 valid) 1.5 m ahead → ≥ 1 false box with the sim rule, **0 with the car rule** at 1.0 / 1.5 / 2.5 / 3.5 m and patterns 10/10, 6/12, 20/8; box 1.5 m ahead in front of a wall → 1 box (x 1.5–1.75 m, |y| < 0.05 m); box 0.3 m left → 1 box; box with 3 silent beams on each side → 1 box; box with only silence around it → 0 (car), 1 (sim); every `DetectorParams` field in both YAMLs. The 15 track tests in `tools/behavior/test_obstacle_detector.py` still pass (sim rule unchanged).

## Parameters: sim vs car
| Parameter | Sim | Car | Why |
|---|---|---|---|
| max_detect_range | 5.0 m | 4.0 m | car: first runs are slow; less to classify |
| no_return_is_open | true | **false** | Gym has no dropouts; LakiBeam silence is not open space (decision 009) |
| others | same | same | NOT TUNED on real bags yet (D3) |

## Test evidence
| Date | Where | What | Result |
|---|---|---|---|
| 16 Nov | Ahmad's laptop | node on the Gym | box seen |
| 18 Nov | workspace | offline on the team track | 0.1 % false (1/1059 scans), 97 % of boxes found 0.5–3 m ahead, ~0.4 ms per scan |
| 9 Dec | workspace (cloud) | P6 car rule | `tests/behavior`: 271 passed, 7 skipped; `tools/behavior/test_obstacle_detector.py`: 15 passed |
| 8 Dec | Ahmad's laptop | same | `tests/behavior` 271 passed, 7 skipped; `tools/behavior/test_obstacle_detector.py` 15 passed; pushed `dcabb95` |

## Known limits
- Box within ~10 cm of a wall can merge with it; single-scan misses at box edges (tracking / 2 s memory in the planner smooth these).
- Car parameters are sim values except `no_return_is_open`; tune on real bags (D3) before trusting `min_points` / `occlusion_margin`.
