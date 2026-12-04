"""Tests for obstacle_detector_core. Run from the repo root:

    python3 -m pytest -q tools/behavior/test_obstacle_detector.py

The map tests ray-cast scans on the real team track (with and without boxes),
so they check the detector where it will actually be used.
"""
import json
import sys
from pathlib import Path

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(HERE))

from obstacle_detector_core import DetectorParams, detect, polar_to_xy, segment  # noqa: E402
from make_box_map import load_centerline, main as make_box_map  # noqa: E402
from sim_scan import (ANGLE_INC, ANGLE_MIN, RANGE_MAX, RANGE_MIN,  # noqa: E402
                      MapRaycaster, world_to_laser)

MAP = REPO / 'maps' / 'uj_technical_loop_v1.yaml'
CENTERLINE = REPO / 'maps' / 'uj_technical_loop_v1_centerline.csv'
BOXES = ['8,0.35,0.25', '17,-0.35,0.25', '26,0.30,0.25']


# ---------------------------------------------------------------- unit tests
def test_beam_angles_follow_ros_convention():
    # angle 0 is straight ahead (+x), +90 deg is to the LEFT (+y)
    pts = polar_to_xy(np.array([2.0, 2.0]), 0.0, np.pi / 2)
    assert np.allclose(pts, [[2.0, 0.0], [0.0, 2.0]], atol=1e-9)


def _synthetic_scan(box=True):
    """Straight wall 3 m ahead; optionally a 0.3 m box 1.5 m ahead."""
    angles = ANGLE_MIN + ANGLE_INC * np.arange(1081)
    with np.errstate(divide='ignore'):
        ranges = np.where(np.cos(angles) > 0.05, 3.0 / np.cos(angles), np.inf)
    if box:
        lateral = 1.5 * np.tan(angles)
        on_box = (np.cos(angles) > 0) & (np.abs(lateral) <= 0.15)
        ranges[on_box] = 1.5 / np.cos(angles[on_box])
    return ranges


def test_box_in_front_of_wall_is_one_obstacle():
    obstacles, _ = detect(_synthetic_scan(True), ANGLE_MIN, ANGLE_INC, RANGE_MIN, RANGE_MAX)
    assert len(obstacles) == 1
    o = obstacles[0]
    assert abs(o.y) < 0.05 and 1.5 < o.x < 1.75
    assert 0.1 < o.radius < 0.25


def test_wall_alone_is_not_an_obstacle():
    obstacles, clusters = detect(_synthetic_scan(False), ANGLE_MIN, ANGLE_INC,
                                 RANGE_MIN, RANGE_MAX)
    assert obstacles == []
    assert len(clusters) >= 1


def test_segment_splits_on_invalid_beam():
    r = np.array([1.0, 1.0, 1.0, np.nan, 1.0, 1.0])
    valid = np.isfinite(r)
    pts = polar_to_xy(np.where(valid, r, 0), 0.0, 0.01)
    assert segment(pts, r, valid, 0.01, 0.1, 3.0) == [(0, 2), (4, 5)]


# ----------------------------------------------------------- team track tests
@pytest.fixture(scope='module')
def maps(tmp_path_factory):
    out = tmp_path_factory.mktemp('maps') / 'boxes'
    args = ['--map', str(MAP), '--centerline', str(CENTERLINE), '--out', str(out)]
    for b in BOXES:
        args += ['--box', b]
    make_box_map(args)
    boxes = json.loads((out.parent / 'boxes_boxes.json').read_text())
    return MapRaycaster(MAP), MapRaycaster(out.with_suffix('.yaml')), boxes


def _poses_along_track(step_m=0.5):
    xy, s = load_centerline(CENTERLINE)
    poses = []
    for target in np.arange(0.0, s[-1], step_m):
        i = int(np.searchsorted(s, target))
        i = min(i, len(xy) - 2)
        yaw = float(np.arctan2(*(xy[i + 1] - xy[i])[::-1]))
        poses.append((float(target), float(xy[i, 0]), float(xy[i, 1]), yaw))
    return poses


def test_no_false_obstacles_on_clean_track(maps):
    clean, _, _ = maps
    false_hits = []
    for s, x, y, yaw in _poses_along_track(0.5):
        obstacles, _ = detect(clean.scan(x, y, yaw, seed=int(s * 10)),
                              ANGLE_MIN, ANGLE_INC, RANGE_MIN, RANGE_MAX)
        false_hits += [(round(s, 1), round(o.x, 2), round(o.y, 2)) for o in obstacles]
    assert false_hits == [], f'walls detected as obstacles at (s, x, y): {false_hits}'


@pytest.mark.parametrize('box_index', [0, 1, 2])
@pytest.mark.parametrize('distance_before', [1.0, 2.0, 3.0])
def test_each_box_is_detected_from_behind(maps, box_index, distance_before):
    _, boxed, boxes = maps
    box = boxes[box_index]
    s_view = box['s'] - distance_before
    pose = min(_poses_along_track(0.1), key=lambda p: abs(p[0] - s_view))
    _, x, y, yaw = pose
    obstacles, _ = detect(boxed.scan(x, y, yaw), ANGLE_MIN, ANGLE_INC, RANGE_MIN, RANGE_MAX)
    bx, by = world_to_laser(box['x'], box['y'], x, y, yaw)
    errors = [np.hypot(o.x - bx, o.y - by) for o in obstacles]
    assert errors and min(errors) < 0.15, (
        f'box {box_index} at laser ({bx:.2f}, {by:.2f}) not found; got '
        f'{[(round(o.x, 2), round(o.y, 2)) for o in obstacles]}')


def test_only_boxes_are_detected_on_boxed_track(maps):
    _, boxed, boxes = maps
    wrong = []
    for s, x, y, yaw in _poses_along_track(0.5):
        obstacles, _ = detect(boxed.scan(x, y, yaw, seed=int(s * 10)),
                              ANGLE_MIN, ANGLE_INC, RANGE_MIN, RANGE_MAX)
        for o in obstacles:
            near_box = any(np.hypot(o.x - bx, o.y - by) < 0.3
                           for bx, by in (world_to_laser(b['x'], b['y'], x, y, yaw)
                                          for b in boxes))
            if not near_box:
                wrong.append((round(s, 1), round(o.x, 2), round(o.y, 2)))
    assert wrong == [], f'non-box detections at (s, x, y): {wrong}'
