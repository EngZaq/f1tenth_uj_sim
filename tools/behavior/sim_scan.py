"""Offline LiDAR simulator for TESTS: ray-cast a 2D scan against a map image.

Lets the detector be tested on the real team track without ROS or the Gym.
Same beam layout as the team's simulator patch: 1081 beams over -135..+135 deg.
"""
from pathlib import Path

import numpy as np
import yaml
from PIL import Image

ANGLE_MIN = np.deg2rad(-135.0)
ANGLE_MAX = np.deg2rad(135.0)
N_BEAMS = 1081
ANGLE_INC = (ANGLE_MAX - ANGLE_MIN) / (N_BEAMS - 1)
RANGE_MIN, RANGE_MAX = 0.05, 25.0


class MapRaycaster:
    def __init__(self, map_yaml):
        map_yaml = Path(map_yaml)
        meta = yaml.safe_load(map_yaml.read_text())
        img = np.array(Image.open(map_yaml.parent / meta['image']).convert('L'))
        self.occupied = img < 128               # black = wall / box
        self.res = float(meta['resolution'])
        self.ox, self.oy = float(meta['origin'][0]), float(meta['origin'][1])
        self.h, self.w = img.shape

    def scan(self, x, y, yaw, noise_std=0.01, max_range=10.0, seed=0):
        """Ranges (N_BEAMS,) seen by a LiDAR at (x, y) facing yaw."""
        angles = yaw + ANGLE_MIN + ANGLE_INC * np.arange(N_BEAMS)
        step = self.res / 2.0
        t = np.arange(step, max_range, step)                    # distances along ray
        px = x + np.outer(np.cos(angles), t)
        py = y + np.outer(np.sin(angles), t)
        cols = np.floor((px - self.ox) / self.res).astype(int)
        rows = (self.h - 1 - np.floor((py - self.oy) / self.res)).astype(int)
        inside = (cols >= 0) & (cols < self.w) & (rows >= 0) & (rows < self.h)
        hit = np.ones_like(inside)                             # outside map = wall
        hit[inside] = self.occupied[rows[inside], cols[inside]]
        first = np.where(hit.any(axis=1), hit.argmax(axis=1), -1)
        ranges = np.where(first >= 0, t[np.clip(first, 0, None)], np.inf)
        rng = np.random.default_rng(seed)
        return ranges + rng.normal(0.0, noise_std, N_BEAMS) * np.isfinite(ranges)


def world_to_laser(px, py, x, y, yaw):
    """A world point expressed in the laser frame at pose (x, y, yaw)."""
    dx, dy = px - x, py - y
    c, s = np.cos(yaw), np.sin(yaw)
    return c * dx + s * dy, -s * dx + c * dy
