# Behaviour layer (build track)

Code for obstacle detection, local planning and the behaviour state machine.
Each module = plain Python logic (`*_core.py`, unit-tested, no ROS) + a thin ROS node.
The same node runs in the simulator and on the car; only the parameter file changes.

## Module 1: boxes on the simulator track (SIMULATION ONLY)

`make_box_map.py` paints square boxes into a COPY of the track map. The simulator's
LiDAR ray-casts against the map image, so the boxes look like real boxes to the scan.
Localization and planning keep using the original map: the car must find the boxes
with its LiDAR.

```bash
uj
zsh scripts/run_sim_boxes.zsh          # simulator with 3 boxes (25 cm)
```

Default boxes: `s,d,side` = `8,0.35,0.25`, `17,-0.35,0.25`, `26,0.30,0.25`
(s = metres along the centerline from the start, d = sideways, + = left).
Other boxes: `BOXES="5,0.3,0.3 20,-0.2,0.25" zsh scripts/run_sim_boxes.zsh`

## Module 2: obstacle detector

```
/scan (LaserScan) ──► obstacle_detector ──► /obstacles (MarkerArray: one cylinder per obstacle)
```

Pipeline per scan: clean ranges, polar to x/y, split into clusters at gaps
(threshold grows with range), keep clusters that are short (≤ 0.6 m) AND stand
apart in depth from what is next to them. Full explanation at the top of
`obstacle_detector_core.py`.

Run (simulator with boxes already running, second terminal):

```bash
uj
python3 tools/behavior/obstacle_detector_node.py --ros-args \
    --params-file config/behavior/obstacle_detector_sim.yaml
```

In Foxglove, 3D panel: enable the `/obstacles` topic. Red cylinders should sit on the boxes.
Drive the car past them with the team's Pure Pursuit command.

Tests (no ROS needed):

```bash
python3 -m pytest -q tools/behavior/test_obstacle_detector.py
```

Measured on ray-cast scans of the team track (16 Nov 2026): 0.1 % false detections
(1 of 1059 scans every 0.1 m around the lap), 97 % of boxes found 0.5–3 m ahead,
about 0.4 ms per scan. Known limits: a box closer than about 10 cm to a wall can merge
with the wall; a box hidden by the inside of a curve is not seen (correctly);
single-scan misses from edge noise are expected and will be smoothed by tracking.

## Ahmad's three checks (module 2)

1. **Interfaces:** with the node running, `ros2 node info /obstacle_detector`.
   Name what it subscribes to, what it publishes, and the message types.
2. **One parameter:** predict first, then try live:
   `ros2 param set /obstacle_detector max_size 0.2`
   What happens to the 25 cm boxes, and why? Set it back to 0.6.
3. **One failure case:** explain in your own words why a short piece of wall is
   NOT reported as an obstacle, and why a box touching the wall might be missed.
