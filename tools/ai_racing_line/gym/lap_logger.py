#!/usr/bin/env python3
"""Gym lap logger for the GA / TUM lines (SIMULATION ONLY). Writes a CSV per tick and a JSON summary on Ctrl-C.

Subscribes: /ego_racecar/odom (pose + speed, Gym truth), /pure_pursuit/status (JSON, the car PP's own status),
/pure_pursuit/target_speed (Float32). Per tick (20 Hz): nearest line point, cross-track error, heading error,
wall clearance of the rear axle and the front bumper (0.305 m ahead) from the despeckled map, speed vs planned.
Laps: counted each time the nearest index wraps from the end of the line to its start.
Summary: lap times (lap 1 = standing start, excluded from the flying lap), max / RMS XTE, max heading error, min
clearance, max speed, number of PP stop reasons seen.

  python3 lap_logger.py --line <csv> --out /tmp/gym_B_ga [--map maps/generated/real_hall_20261210.yaml]
"""
import argparse
import csv
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from track import load_map  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--line', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--map', default=str(HERE.parents[2] / 'reference/real_car/maps_20261210/map_clean.yaml'))
    ap.add_argument('--odom', default='/ego_racecar/odom')
    a, ros_args = ap.parse_known_args()
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from std_msgs.msg import Float32, String

    ln = np.genfromtxt(a.line, delimiter=',', names=True)
    X, Y, YAW = (np.asarray(ln[c], float) for c in ('x', 'y', 'yaw'))
    n = len(X)
    gm = load_map(a.map)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)

    class Logger(Node):
        def __init__(self):
            super().__init__('ga_lap_logger')
            self.pose = None
            self.v = 0.0
            self.status = {}
            self.v_target = float('nan')
            self.idx = None
            self.t_lap0 = None
            self.laps = []
            self.rows = []
            self.reasons = {}
            self.create_subscription(Odometry, a.odom, self.on_odom, 10)
            self.create_subscription(String, '/pure_pursuit/status', self.on_status, 10)
            self.create_subscription(Float32, '/pure_pursuit/target_speed', self.on_vt, 10)
            self.create_timer(0.05, self.tick)
            self.get_logger().info(f'logging {a.line} ({n} points) -> {out}')

        def on_odom(self, m):
            q = m.pose.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, yaw)
            self.v = math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y)

        def on_status(self, m):
            try:
                self.status = json.loads(m.data)
            except ValueError:
                self.status = {}
            r = self.status.get('reason')
            if r:
                self.reasons[r] = self.reasons.get(r, 0) + 1

        def on_vt(self, m):
            self.v_target = float(m.data)

        def tick(self):
            if self.pose is None:
                return
            x, y, th = self.pose
            now = time.monotonic()
            if self.idx is None:
                k = int(np.argmin((X - x) ** 2 + (Y - y) ** 2))
            else:
                w = np.arange(self.idx, self.idx + 80) % n
                k = int(w[np.argmin((X[w] - x) ** 2 + (Y[w] - y) ** 2)])
                if k < self.idx and self.idx - k > n / 2:
                    if self.t_lap0 is not None:
                        self.laps.append(now - self.t_lap0)
                        self.get_logger().info(f'lap {len(self.laps)}: {self.laps[-1]:.2f} s')
                    self.t_lap0 = now
            if self.t_lap0 is None and self.v > 0.05:
                self.t_lap0 = now                       # lap 1 starts when the car first moves
            self.idx = k
            xte = (x - X[k]) * -math.sin(YAW[k]) + (y - Y[k]) * math.cos(YAW[k])
            herr = (th - YAW[k] + math.pi) % (2 * math.pi) - math.pi
            fx, fy = x + 0.305 * math.cos(th), y + 0.305 * math.sin(th)
            clr = gm.clear(np.array([x, fx]), np.array([y, fy]))
            self.rows.append((round(now, 3), round(x, 4), round(y, 4), round(th, 4), round(self.v, 3),
                              round(self.v_target, 3), k, round(xte, 4), round(math.degrees(herr), 2),
                              round(float(clr[0]), 3), round(float(clr[1]), 3), self.status.get('reason') or ''))

        def summary(self):
            r = np.array([row[4:11] for row in self.rows], dtype=float) if self.rows else np.zeros((0, 7))
            moving = r[:, 0] > 0.1 if len(r) else np.zeros(0, bool)
            fly = self.laps[1:] if len(self.laps) > 1 else []
            return dict(line=a.line, laps=len(self.laps), lap_times_s=[round(t, 3) for t in self.laps],
                        flying_lap_mean_s=round(float(np.mean(fly)), 3) if fly else None,
                        xte_max_m=round(float(np.abs(r[moving, 3]).max()), 3) if moving.any() else None,
                        xte_rms_m=round(float(np.sqrt(np.mean(r[moving, 3] ** 2))), 3) if moving.any() else None,
                        heading_err_max_deg=round(float(np.abs(r[moving, 4]).max()), 1) if moving.any() else None,
                        clearance_rear_min_m=round(float(r[moving, 5].min()), 3) if moving.any() else None,
                        clearance_front_min_m=round(float(r[moving, 6].min()), 3) if moving.any() else None,
                        v_max_mps=round(float(r[:, 0].max()), 3) if len(r) else None,
                        pp_stop_reason_ticks=self.reasons)

    rclpy.init(args=ros_args)
    node = Logger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        with open(out / 'ticks.csv', 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t', 'x', 'y', 'yaw', 'v', 'v_target', 'idx', 'xte_m', 'herr_deg', 'clr_rear_m',
                        'clr_front_m', 'pp_reason'])
            w.writerows(node.rows)
        s = node.summary()
        (out / 'summary.json').write_text(json.dumps(s, indent=1))
        print(json.dumps(s, indent=1))
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
