#!/usr/bin/env python3
"""N2c (S5, 9 Dec): make a global path in the TEAM's race_path.py format from a sim lap, with the team's own code.

On the car the global path comes from the team's `race_path.py` (saved map + recorded lap -> path_<tag>.csv with
`x,y,yaw,s,curvature`). In the Gym we have no recorded LakiBeam lap, so this tool gives the team's real `build_path`
(smoothing spline, push away from walls, curvature check) our sim lap instead, and writes the file exactly like the
team's writer. Our global path node / planner then run on a path made by the team's code, in the team's format.

Usage (laptop, from the sim repo, venv active):
  python3 tools/behavior/make_team_format_path.py --car-repo ~/f1tenth_uj_car \\
      --lap maps/uj_technical_loop_v1_centerline.csv --map maps/uj_technical_loop_v1.yaml \\
      --out reference/generated/sim_race_path.csv --wheelbase 0.33
Needs numpy, scipy, PIL, yaml. Nothing in the car repo is changed; it is only imported.
"""
import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np
import yaml
from PIL import Image


def load_team(car_repo):
    d = str(Path(car_repo).expanduser() / "tools/real_car_tests")
    if not (Path(d) / "race_path.py").is_file():
        raise SystemExit(f"no race_path.py in {d}: is --car-repo the clone of EngZaq/f1tenth_uj?")
    if d not in sys.path:
        sys.path.insert(0, d)
    import race_path
    return race_path


def grid_from_yaml(rp, map_yaml):
    """The team GridMap reads PGM only; the sim map is PNG -> build the occupancy here, same thresholds."""
    y = yaml.safe_load(Path(map_yaml).read_text())
    img = np.asarray(Image.open(Path(map_yaml).parent / y["image"]).convert("L"), dtype=float)
    p = img / 255.0 if y.get("negate") else (255.0 - img) / 255.0
    occ = (p > float(y["occupied_thresh"]))[::-1]
    gm = rp.GridMap(occ=occ, res=float(y["resolution"]), origin=(float(y["origin"][0]), float(y["origin"][1])))
    gm.free = (p < float(y["free_thresh"]))[::-1]
    return gm


def read_lap(lap_csv):
    a = np.genfromtxt(lap_csv, delimiter=",", names=True)
    if "x_m" in a.dtype.names:
        return a["x_m"], a["y_m"]
    return a["x"], a["y"]


def make(car_repo, lap_csv, map_yaml, out_csv, wheelbase, ds=0.05, smooth_m=0.6, margin=0.85, clear_des=0.45):
    rp = load_team(car_repo)
    gm = grid_from_yaml(rp, map_yaml)
    px, py = read_lap(lap_csv)
    path = rp.build_path(px, py, ds, smooth_m, wheelbase, margin, gm, clear_des)
    out_csv = Path(out_csv)
    out_csv.parent.mkdir(parents=True, exist_ok=True)
    with open(out_csv, "w", newline="") as fp:                         # = race_path.write_outputs, path part
        w = csv.writer(fp)
        w.writerow(["x", "y", "yaw", "s", "curvature"])
        for i in range(len(path["x"])):
            w.writerow(["%.4f" % path["x"][i], "%.4f" % path["y"][i], "%.5f" % path["yaw"][i],
                        "%.4f" % path["s"][i], "%.5f" % path["kappa"][i]])
    clear = rp.clearance(gm, path["x"], path["y"])
    return dict(out=str(out_csv), points=int(len(path["x"])), length_m=round(float(path["length"]), 3),
                feasible=bool(path["feasible"]), kappa_max_left=round(float(path["kappa"].max()), 4),
                kappa_max_right=round(float(-path["kappa"].min()), 4),
                kappa_limit=[round(path["kappa_left_max"], 4), round(path["kappa_right_max"], 4)],
                clearance_min_m=round(float(clear.min()), 3), max_deviation_from_lap_m=round(path["max_dev_from_lap_m"], 3))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--car-repo", required=True)
    ap.add_argument("--lap", required=True)
    ap.add_argument("--map", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--wheelbase", type=float, default=0.33, help="0.33 Gym car; 0.26 real car")
    a = ap.parse_args()
    print(json.dumps(make(a.car_repo, a.lap, a.map, a.out, a.wheelbase), indent=1))


if __name__ == "__main__":
    main()
