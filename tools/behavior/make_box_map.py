#!/usr/bin/env python3
"""Make a copy of a simulator track map with square boxes painted on it.

SIMULATION ONLY. The simulator's LiDAR ray-casts against the map image, so a
box painted as occupied (black) pixels behaves like a real box for the scan.
Localization, planning and evaluation must keep using the ORIGINAL map: the
boxes are obstacles the car has to discover with its LiDAR, not map knowledge.

Boxes are placed along the track centerline: distance s along the line (m),
sideways offset d (m, + = left of driving direction) and side length (m).

Example:
  python3 tools/behavior/make_box_map.py \
      --map maps/uj_technical_loop_v1.yaml \
      --centerline maps/uj_technical_loop_v1_centerline.csv \
      --box 8,0.35,0.25 --box 17,-0.35,0.25 --box 26,0.30,0.25 \
      --out maps/generated/uj_technical_loop_v1_boxes
"""
from pathlib import Path
import argparse
import json

import numpy as np
import yaml
from PIL import Image


def load_centerline(path):
    """Return (xy, s): centerline points (N, 2) and arc length at each point (N,)."""
    data = np.loadtxt(path, delimiter=',', skiprows=1)
    xy = data[:, :2]
    seg = np.hypot(*np.diff(xy, axis=0).T)
    s = np.concatenate(([0.0], np.cumsum(seg)))
    return xy, s


def box_center(xy, s, s_box, d_box):
    """World (x, y, heading) of a box at arc length s_box, lateral offset d_box.

    Heading is the local track direction, so the box is aligned with the track.
    The left normal of direction (cos h, sin h) is (-sin h, cos h).
    """
    s_box = s_box % s[-1]                      # wrap around the closed loop
    i = int(np.clip(np.searchsorted(s, s_box) - 1, 0, len(xy) - 2))
    t = (s_box - s[i]) / max(s[i + 1] - s[i], 1e-9)
    p = xy[i] + t * (xy[i + 1] - xy[i])
    h = np.arctan2(*(xy[i + 1] - xy[i])[::-1])
    normal = np.array([-np.sin(h), np.cos(h)])
    c = p + d_box * normal
    return float(c[0]), float(c[1]), float(h)


def box_corners(cx, cy, heading, side):
    """Four corners (4, 2) of a square box of given side, rotated by heading."""
    half = side / 2.0
    local = np.array([[half, half], [-half, half], [-half, -half], [half, -half]])
    rot = np.array([[np.cos(heading), -np.sin(heading)],
                    [np.sin(heading), np.cos(heading)]])
    return local @ rot.T + np.array([cx, cy])


def paint_box(raster, meta, corners):
    """Set every pixel whose centre lies inside the (convex) box to 0 = occupied.

    Image row 0 is the TOP of the map, so y grows upward while rows grow
    downward: row = height - 1 - (y - origin_y) / resolution.
    Returns the number of pixels painted.
    """
    res = float(meta['resolution'])
    ox, oy = float(meta['origin'][0]), float(meta['origin'][1])
    height, width = raster.shape
    xmin, ymin = corners.min(axis=0)
    xmax, ymax = corners.max(axis=0)
    c0 = max(int(np.floor((xmin - ox) / res)), 0)
    c1 = min(int(np.ceil((xmax - ox) / res)), width - 1)
    r0 = max(int(np.floor(height - 1 - (ymax - oy) / res)), 0)
    r1 = min(int(np.ceil(height - 1 - (ymin - oy) / res)), height - 1)
    cols, rows = np.meshgrid(np.arange(c0, c1 + 1), np.arange(r0, r1 + 1))
    px = ox + (cols + 0.5) * res
    py = oy + (height - 1 - rows + 0.5) * res
    pts = np.stack([px, py], axis=-1)
    inside = np.ones(px.shape, dtype=bool)
    for k in range(4):                         # inside a convex polygon:
        a, b = corners[k], corners[(k + 1) % 4]  # left of every edge (CCW)
        edge = b - a
        rel = pts - a
        inside &= (edge[0] * rel[..., 1] - edge[1] * rel[..., 0]) >= 0
    raster[rows[inside], cols[inside]] = 0
    return int(inside.sum())


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--map', required=True, help='original map .yaml')
    ap.add_argument('--centerline', required=True, help='centerline CSV x,y,w_right,w_left')
    ap.add_argument('--box', action='append', required=True,
                    help='s,d,side in metres; repeat for more boxes')
    ap.add_argument('--out', required=True, help='output path without extension')
    args = ap.parse_args(argv)

    map_yaml = Path(args.map)
    meta = yaml.safe_load(map_yaml.read_text())
    image = map_yaml.parent / meta['image']
    raster = np.array(Image.open(image).convert('L'))
    xy, s = load_centerline(args.centerline)

    boxes = []
    for spec in args.box:
        s_box, d_box, side = (float(v) for v in spec.split(','))
        cx, cy, h = box_center(xy, s, s_box, d_box)
        n = paint_box(raster, meta, box_corners(cx, cy, h, side))
        if n == 0:
            raise SystemExit(f'Box {spec} painted no pixels: is it outside the map?')
        boxes.append({'s': s_box, 'd': d_box, 'side': side,
                      'x': round(cx, 4), 'y': round(cy, 4), 'heading': round(h, 4)})

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(raster).save(out.with_suffix('.png'))
    new_meta = dict(meta, image=out.with_suffix('.png').name)
    # <name>.yaml      for map_server / Foxglove (ROS map format, keeps 'mode')
    out.with_suffix('.yaml').write_text(yaml.safe_dump(new_meta, sort_keys=False))
    # <name>_map.yaml  for the simulator's track loader, which rejects 'mode'
    # (same convention as the team's maps/uj_technical_loop_v1_map.yaml)
    gym_meta = {k: v for k, v in new_meta.items() if k != 'mode'}
    out.with_name(out.name + '_map.yaml').write_text(yaml.safe_dump(gym_meta, sort_keys=False))
    # The simulator also loads <name>_centerline.csv if present: keep it next to the map.
    out.with_name(out.name + '_centerline.csv').write_text(Path(args.centerline).read_text())
    out.with_name(out.name + '_boxes.json').write_text(json.dumps(boxes, indent=2))
    for b in boxes:
        print(f"box s={b['s']:.1f} m d={b['d']:+.2f} m side={b['side']:.2f} m -> "
              f"map ({b['x']:.2f}, {b['y']:.2f})")
    print(f'wrote {out.with_suffix(".yaml")} (+ .png, _boxes.json)')


if __name__ == '__main__':
    main()
