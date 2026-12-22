#!/usr/bin/env python3
"""Track model for the GA racing line (AI course project). NumPy / SciPy only, no ROS.

Input: a saved map (map_server YAML + PGM) and a reference lap in the team race-path format
(x,y,yaw,s,curvature[,...], from race_path.py). Output: a Track with
  ref   (n, 2) reference points, uniform spacing ds, closed loop (first point not repeated)
  nrm   (n, 2) unit LEFT normals
  lo/hi (n,)   allowed sideways offset along the normal [m] (+ = left), from the wall clearance
               (>= clear_m to the nearest occupied cell, specks removed) and <= max_dev from the reference
  clear(x, y)  distance to the nearest occupied cell [m]

Same rules as the team's race_path.py --method fit: specks (occupied blobs <= 8 cells) are ignored, the line keeps
clear_m (0.45) from walls and stays within max_dev (0.6) of the driven lap. A point with no clear offset keeps a
zero-width corridor at its best offset (race_path: "blocked points stay on the driven lap").
"""
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from PIL import Image
from scipy import ndimage
from scipy.interpolate import CubicSpline

SPECK_CELLS = 8


@dataclass
class GridMap:
    occ: np.ndarray        # bool, rows top -> bottom (PGM order)
    res: float
    ox: float
    oy: float
    edt: np.ndarray        # distance to nearest occupied cell [m], same shape

    def clear(self, x, y):
        """Distance [m] to the nearest occupied cell at world points (bilinear)."""
        h = self.occ.shape[0]
        col = (np.asarray(x) - self.ox) / self.res - 0.5
        row = (h - 1) - ((np.asarray(y) - self.oy) / self.res - 0.5)
        return ndimage.map_coordinates(self.edt, [row, col], order=1, mode='nearest')


def load_map(yaml_file, speck_cells=SPECK_CELLS):
    import yaml
    meta = yaml.safe_load(Path(yaml_file).read_text())
    img = np.asarray(Image.open(Path(yaml_file).parent / meta['image']).convert('L'), dtype=float)
    neg = int(meta.get('negate', '0'))
    p = (img / 255.0) if neg else (255.0 - img) / 255.0          # occupancy probability
    occ = p > float(meta.get('occupied_thresh', 0.65))
    specks = 0
    if speck_cells > 0:
        lab, n = ndimage.label(occ, structure=np.ones((3, 3), int))
        sizes = np.bincount(lab.ravel(), minlength=n + 1)
        small = np.nonzero((sizes <= speck_cells) & (np.arange(n + 1) > 0))[0]
        occ = occ & ~np.isin(lab, small)
        specks = int(small.size)
    res = float(meta['resolution'])
    ox, oy = float(meta['origin'][0]), float(meta['origin'][1])
    edt = ndimage.distance_transform_edt(~occ) * res
    gm = GridMap(occ, res, ox, oy, edt)
    gm.specks = specks
    return gm


def load_path_csv(csv_file):
    """Team race path (header x,y,...) -> (x, y)."""
    a = np.genfromtxt(csv_file, delimiter=',', names=True)
    xs, ys = ('x', 'y') if 'x' in a.dtype.names else ('x_m', 'y_m')      # race path or TUM centerline format
    return np.asarray(a[xs], float), np.asarray(a[ys], float)


def resample_closed(x, y, ds):
    """Closed polyline -> periodic spline -> uniform spacing ds (last point not repeated)."""
    P = np.column_stack([x, y])
    if np.hypot(*(P[0] - P[-1])) < 1e-9:
        P = P[:-1]
    P = np.vstack([P, P[:1]])
    t = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(P, axis=0).T))])
    cs = CubicSpline(t, P, bc_type='periodic')
    # arc length of the spline itself (fine sampling), then uniform
    tf = np.linspace(0, t[-1], 20 * len(t))
    pf = cs(tf)
    sf = np.concatenate([[0], np.cumsum(np.hypot(*np.diff(pf, axis=0).T))])
    L = sf[-1]
    n = int(round(L / ds))
    s = np.arange(n) * (L / n)
    return cs(np.interp(s, sf, tf)), L


@dataclass
class Track:
    ref: np.ndarray
    nrm: np.ndarray
    lo: np.ndarray
    hi: np.ndarray
    length: float
    ds: float
    gm: GridMap
    clear_m: float
    max_dev: float
    blocked: np.ndarray    # bool: no clear offset at this point

    @property
    def n(self):
        return self.ref.shape[0]


def build_track(map_yaml, path_csv, ds=0.05, clear_m=0.45, max_dev=0.6, step=0.01, speck_cells=SPECK_CELLS):
    gm = load_map(map_yaml, speck_cells)
    x, y = load_path_csv(path_csv)
    return track_from_xy(gm, x, y, ds, clear_m, max_dev, step)


def dev_from(anchor, X, Y):
    """Distance of points to the closed anchor polyline (dense, 0.05 m): nearest-vertex distance."""
    from scipy.spatial import cKDTree
    return cKDTree(anchor).query(np.column_stack([np.ravel(X), np.ravel(Y)]))[0].reshape(np.shape(X))


PIN = None   # (x, y, radius m, max move m) or None; set by run_ga2.py --pin-start


def track_from_xy(gm, x, y, ds=0.05, clear_m=0.45, max_dev=0.6, step=0.01, anchor=None):
    """anchor (m, 2): the driven lap. None = the reference itself (offset <= max_dev); otherwise the max-move rule
    is checked as the distance to the anchor, so a re-referenced track keeps the ORIGINAL corridor."""
    ref, L = resample_closed(x, y, ds)
    tan = np.roll(ref, -1, axis=0) - np.roll(ref, 1, axis=0)
    tan /= np.linalg.norm(tan, axis=1, keepdims=True)
    nrm = np.column_stack([-tan[:, 1], tan[:, 0]])                    # left
    span = max_dev if anchor is None else 2 * max_dev
    offs = np.arange(-span, span + step / 2, step)
    X = ref[:, None, 0] + offs[None, :] * nrm[:, None, 0]
    Y = ref[:, None, 1] + offs[None, :] * nrm[:, None, 1]
    C = gm.clear(X.ravel(), Y.ravel()).reshape(X.shape)
    ok = C >= clear_m
    if anchor is not None:
        ok &= dev_from(anchor, X, Y) <= max_dev
    if PIN is not None:
        # 22 Dec: near the start tape the line must stay on the driven / reference lap (the car starts there and the
        # driver's start checks are 0.6 m / 45 deg): candidates within PIN r of (px, py) may move at most PIN dev
        px, py, r_pin, dev_pin = PIN
        near = np.hypot(X - px, Y - py) < r_pin
        dev = dev_from(anchor, X, Y) if anchor is not None else np.abs(offs)[None, :] + 0 * X
        ok &= ~(near & (dev > dev_pin))
    lo, hi = np.zeros(len(ref)), np.zeros(len(ref))
    blocked = np.zeros(len(ref), bool)
    j0 = int(np.argmin(np.abs(offs)))
    for i in range(len(ref)):
        if not ok[i].any():
            blocked[i] = True
            lo[i] = hi[i] = offs[int(np.argmax(C[i]))]
            continue
        # the clear interval that contains 0, else the clear interval nearest to 0
        idx = np.flatnonzero(ok[i])
        k = idx[np.argmin(np.abs(idx - j0))]
        a = k
        while a - 1 >= 0 and ok[i, a - 1]:
            a -= 1
        b = k
        while b + 1 < len(offs) and ok[i, b + 1]:
            b += 1
        lo[i], hi[i] = offs[a], offs[b]
    return Track(ref, nrm, lo, hi, L, L / len(ref), gm, clear_m, max_dev, blocked)
