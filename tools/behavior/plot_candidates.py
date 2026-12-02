#!/usr/bin/env python3
"""Plot local-planner candidates on the team route (no ROS).

Usage (after `uj`):
  python3 tools/behavior/plot_candidates.py --s0 30 --out docs/behavior/figures/candidates_s30.png
"""
import argparse
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from frenet_core import load_path, sd_to_xy  # noqa: E402
from local_planner_core import make_candidates  # noqa: E402

ROUTE = HERE.parents[1] / "reference/generated/uj_technical_slam_01_registered.csv"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--route", default=str(ROUTE))
    ap.add_argument("--s0", type=float, default=30.0)
    ap.add_argument("--d0", type=float, default=0.0)
    ap.add_argument("--L", type=float, default=2.0)
    ap.add_argument("--hold", type=float, default=1.0)
    ap.add_argument("--out", default="candidates.png")
    a = ap.parse_args()
    p = load_path(a.route)
    offs = np.round(np.arange(-0.6, 0.61, 0.15), 2)
    c = make_candidates(p, a.s0, a.d0, offs, a.L, a.hold)
    fig, ax = plt.subplots(figsize=(7, 7))
    bx, by = sd_to_xy(p, np.linspace(0, p.length, 600), 0.0)
    ax.plot(bx, by, color="0.6", lw=1, label="team route (d = 0)")
    for i, side in enumerate((-0.7, 0.7)):
        ex, ey = sd_to_xy(p, np.linspace(0, p.length, 600), side)
        ax.plot(ex, ey, color="0.8", lw=0.8, ls="--", label="d = +-0.7 m (about the track edge)" if i == 0 else None)
    cmap = plt.get_cmap("coolwarm")
    for j, o in enumerate(offs):
        ax.plot(c["x"][j], c["y"][j], color=cmap((o + 0.6) / 1.2), lw=1.6, label=f"target d = {o:+.2f} m")
    cx, cy = sd_to_xy(p, a.s0, a.d0)
    ax.plot(cx, cy, "ko", ms=6, label="car (s0)")
    pad = 1.0
    ax.set_xlim(c["x"].min() - pad, c["x"].max() + pad)
    ax.set_ylim(c["y"].min() - pad, c["y"].max() + pad)
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.set_title(f"Local-planner candidates: s0 = {a.s0} m, shift L = {a.L} m, hold = {a.hold} m")
    ax.legend(fontsize=7, loc="best")
    fig.tight_layout()
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(a.out, dpi=130)
    print(f"saved {a.out}")


if __name__ == "__main__":
    main()
