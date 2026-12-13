#!/usr/bin/env python3
"""Gym map + sim config for a line's track (SIMULATION ONLY). No ROS needed. Default map: the real hall.

  python3 make_gym_map.py --line <ga_line.csv> --base-cfg <installed sim.yaml> --out-dir <dir>

1. map: reference/real_car/maps_20261210/map_clean.pgm with the specks (occupied blobs <= 8 cells, as race_path /
   track.py) set free -> <dir>/real_hall_20261210.pgm + .yaml (same resolution / origin). The GA corridor was built
   on this despeckled map, so the Gym walls = the walls the line was planned against.
2. sim config: a copy of the installed sim.yaml with map_path / map_img_ext pointing at it and the start pose
   (sx, sy, stheta) = the first point of the line, so the car starts ON the line, facing along it.
The installed sim.yaml is never edited.
"""
import argparse
import math
from pathlib import Path

import numpy as np
import yaml
from PIL import Image
from scipy import ndimage

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
SRC = REPO / 'reference/real_car/maps_20261210/map_clean.yaml'


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--line', required=True)
    ap.add_argument('--base-cfg', required=True)
    ap.add_argument('--out-dir', default=str(REPO / 'maps/generated'))
    ap.add_argument('--speck-cells', type=int, default=8)
    ap.add_argument('--map', default=str(SRC), help='source map yaml (default: the real hall, maps_20261210)')
    ap.add_argument('--name', default='real_hall_20261210', help='output map name')
    a = ap.parse_args()
    out = Path(a.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    src = Path(a.map)
    meta = yaml.safe_load(src.read_text())
    img = np.array(Image.open(src.parent / meta['image']).convert('L'))
    occ = (255.0 - img) / 255.0 > float(meta['occupied_thresh'])
    lab, n = ndimage.label(occ, structure=np.ones((3, 3), int))
    sizes = np.bincount(lab.ravel(), minlength=n + 1)
    small = np.nonzero((sizes <= a.speck_cells) & (np.arange(n + 1) > 0))[0]
    img[np.isin(lab, small)] = 254
    stem = out / a.name
    # Same convention as tools/behavior/make_box_map.py (works with this Gym, S9):
    #   <name>.png + <name>.yaml (ROS map format, keeps 'mode', for map_server / Foxglove)
    #   <name>_map.yaml          (the Gym's track loader rejects 'mode')
    #   <name>_centerline.csv    (optional; copied when the source map has one)
    Image.fromarray(img).save(str(stem) + '.png')
    meta['image'] = stem.name + '.png'
    Path(str(stem) + '.yaml').write_text(yaml.safe_dump(meta, sort_keys=False))
    gym_meta = {k: v for k, v in meta.items() if k != 'mode'}
    Path(str(stem) + '_map.yaml').write_text(yaml.safe_dump(gym_meta, sort_keys=False))
    cl = src.with_name(src.stem + '_centerline.csv')
    if cl.exists():
        Path(str(stem) + '_centerline.csv').write_text(cl.read_text())
    else:
        # The Gym's track loader REQUIRES a centerline or raceline (13 Dec: the hall run died with
        # "Please provide a centerline/raceline"). Use the line itself, TUM format, widths from its wall columns.
        ln = np.genfromtxt(a.line, delimiter=',', names=True)
        wr = ln['wall_right_m'] if 'wall_right_m' in ln.dtype.names else np.full(len(ln), 0.5)
        wl = ln['wall_left_m'] if 'wall_left_m' in ln.dtype.names else np.full(len(ln), 0.5)
        rows = '\n'.join('%.6f,%.6f,%.4f,%.4f' % r for r in zip(ln['x'], ln['y'], wr, wl))
        Path(str(stem) + '_centerline.csv').write_text('x_m,y_m,w_tr_right_m,w_tr_left_m\n' + rows + '\n')
    line = np.genfromtxt(a.line, delimiter=',', names=True)
    sx, sy, sth = float(line['x'][0]), float(line['y'][0]), float(line['yaw'][0])
    cfg = yaml.safe_load(Path(a.base_cfg).read_text())
    p = cfg['bridge']['ros__parameters']
    p['map_path'] = str(stem)
    p['map_img_ext'] = '.png'
    p['sx'], p['sy'], p['stheta'] = round(sx, 4), round(sy, 4), round(sth, 5)
    cfg_out = out / f'sim_{a.name}.yaml'
    cfg_out.write_text(yaml.safe_dump(cfg, sort_keys=False))
    print(f'map {stem}.png ({len(small)} specks removed); start ({sx:.3f}, {sy:.3f}, {math.degrees(sth):.1f} deg)')
    print(f'config {cfg_out}')


if __name__ == '__main__':
    main()
