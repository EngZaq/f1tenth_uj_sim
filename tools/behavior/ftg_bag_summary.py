#!/usr/bin/env python3
"""Summarise a Follow-the-Gap run from a rosbag2 bag (sim or car). Needs ROS (rosbag2_py).

Reads /scan, /drive and (if present) /tf, and reports:
  - duration, scan and drive rates
  - speed: mean, time stopped (speed 0), steering range
  - closest wall: smallest LiDAR range, and "contact" = any scan point inside the
    car body box (laser frame: x -0.396..+0.184 m, |y| < 0.155 m; sim geometry)
  - laps and lap times, if the bag has the car pose (map -> *base_link on /tf)
    and a centerline CSV is given
Writes a small CSV (one row per scan: t, x, y, speed, steer, min_range, contact)
that is easy to plot or send.

Usage (after `uj`):
  python3 tools/behavior/ftg_bag_summary.py results/2026-12-01_ftg_sim_run3 \
      --centerline maps/uj_technical_loop_v1_centerline.csv
"""
import argparse
import csv
import math
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

BODY_X = (-0.396, 0.184)   # m, laser frame (laser 0.10 m ahead of base_link, body 0.58 m)
BODY_Y = 0.155             # m, half-width 0.31 / 2


def open_reader(bag):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = [t for t in ('/scan', '/drive', '/tf') if t in types]
    reader.set_filter(rosbag2_py.StorageFilter(topics=wanted))
    return reader, {t: get_message(types[t]) for t in wanted}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--centerline', default=None)
    ap.add_argument('--out', default=None, help='CSV path (default: <bag>_summary.csv)')
    a = ap.parse_args()
    out = Path(a.out or str(Path(a.bag)) + '_summary.csv')

    reader, msg_types = open_reader(a.bag)
    pose = None                      # latest (x, y) of the car
    cmd = (0.0, 0.0)                 # latest (speed, steer)
    rows = []
    n_drive = 0
    while reader.has_next():
        topic, data, t_ns = reader.read_next()
        t = t_ns * 1e-9
        if topic == '/tf':
            for tr in deserialize_message(data, msg_types['/tf']).transforms:
                if tr.header.frame_id.endswith('map') and tr.child_frame_id.endswith('base_link'):
                    pose = (tr.transform.translation.x, tr.transform.translation.y)
        elif topic == '/drive':
            m = deserialize_message(data, msg_types['/drive'])
            cmd = (m.drive.speed, m.drive.steering_angle)
            n_drive += 1
        elif topic == '/scan':
            m = deserialize_message(data, msg_types['/scan'])
            r = np.asarray(m.ranges, dtype=float)
            ok = np.isfinite(r) & (r > m.range_min)
            ang = m.angle_min + np.arange(r.size) * m.angle_increment
            x, y = r * np.cos(ang), r * np.sin(ang)
            contact = bool(np.any(ok & (x > BODY_X[0]) & (x < BODY_X[1]) & (np.abs(y) < BODY_Y)))
            rows.append([t, *(pose if pose else (math.nan, math.nan)), cmd[0], cmd[1],
                         float(r[ok].min()) if ok.any() else math.nan, int(contact)])

    if not rows:
        print('no /scan messages in the bag')
        return
    A = np.array(rows, dtype=float)
    t0 = A[0, 0]
    A[:, 0] -= t0
    with open(out, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['t_s', 'x_m', 'y_m', 'speed_mps', 'steer_rad', 'min_range_m', 'contact'])
        w.writerows([[round(v, 4) for v in row] for row in A.tolist()])

    dur = A[-1, 0]
    dt = np.diff(A[:, 0], append=A[-1, 0])
    stopped = dt[A[:, 3] == 0].sum()
    print('==== ftg_bag_summary ====')
    print(f'bag                : {a.bag}')
    print(f'duration           : {dur:.1f} s   scans {len(A)} ({len(A) / max(dur, 1e-9):.1f} Hz)'
          f'   drive msgs {n_drive}')
    print(f'speed              : mean {A[:, 3].mean():.2f} m/s, max {A[:, 3].max():.2f}; '
          f'stopped {stopped:.1f} s ({100 * stopped / max(dur, 1e-9):.1f} %)')
    print(f'steering           : {A[:, 4].min():+.3f} .. {A[:, 4].max():+.3f} rad')
    mr = A[:, 5]
    print(f'closest wall       : {np.nanmin(mr):.3f} m (scan min); '
          f'5th percentile {np.nanpercentile(mr, 5):.3f} m')
    nc = int(A[:, 6].sum())
    first = A[A[:, 6] > 0, 0]
    print(f'contact (body box) : {nc} scans' + (f', first at t = {first[0]:.1f} s' if nc else ''))

    have_pose = np.isfinite(A[:, 1]).any()
    if a.centerline and have_pose:
        cl = np.loadtxt(a.centerline, delimiter=',', skiprows=1)[:, :2]
        seg = np.hypot(*np.diff(np.vstack([cl, cl[:1]]), axis=0).T)
        S = np.concatenate([[0.0], np.cumsum(seg)])[:-1]
        lap_len = seg.sum()
        P = A[np.isfinite(A[:, 1])]
        idx = np.array([int(np.argmin(np.hypot(cl[:, 0] - x, cl[:, 1] - y))) for x, y in P[:, 1:3]])
        ds = np.diff(S[idx])
        ds = (ds + lap_len / 2) % lap_len - lap_len / 2      # wrap at the start line
        prog = np.concatenate([[0.0], np.cumsum(ds)])
        laps = prog[-1] / lap_len
        cross = [P[np.argmax(prog >= k * lap_len), 0] for k in range(1, int(laps) + 1)]
        times = np.diff([P[0, 0]] + cross)
        print(f'laps               : {laps:.2f} (centerline {lap_len:.1f} m, direction '
              f'{"forward" if laps >= 0 else "BACKWARD"})')
        if len(times):
            print('lap times          : ' + ', '.join(f'{x:.1f} s' for x in times))
    elif a.centerline:
        print('laps               : no map -> base_link pose in /tf, cannot count laps')
    print(f'CSV                : {out}')


if __name__ == '__main__':
    main()
