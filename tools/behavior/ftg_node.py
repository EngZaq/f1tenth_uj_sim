#!/usr/bin/env python3
"""ROS 2 node: Follow-the-Gap (M3). Same code in the simulator and on the car.

Subscribes  scan_topic   sensor_msgs/LaserScan          (default /scan)
Publishes   drive_topic  ackermann_msgs/AckermannDriveStamped
              sim: /drive          car: /drive_shadow only (live on the car = team
              reactive_driver mode:=ftg calling ftg_core.ftg_desired, SPRINT Phase 2c)
            marker_topic visualization_msgs/MarkerArray  (default /ftg/markers)
              green sphere = aim point, two blue cubes = gap ends (scan frame)

All logic is ftg_step() in ftg_core.py (no ROS, unit-tested). This file only
converts messages, plus one safety rule: if no scan arrived for scan_timeout
seconds, it publishes speed 0 (the LiDAR or the driver died).

Run (after `uj`, simulator running, team Pure Pursuit NOT running: both publish /drive):
  python3 tools/behavior/ftg_node.py --ros-args \
      --params-file config/behavior/ftg_sim.yaml
Tune live:
  ros2 param set /ftg v_max 1.5
"""
import math
import sys
import time
from dataclasses import fields
from pathlib import Path

import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray

sys.path.insert(0, str(Path(__file__).resolve().parent))
from ftg_core import FtgParams, ftg_step  # noqa: E402


class FtgNode(Node):

    def __init__(self):
        super().__init__('ftg')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('drive_topic', '/drive')
        self.declare_parameter('marker_topic', '/ftg/markers')
        self.declare_parameter('scan_timeout', 0.25)   # s
        # Every FtgParams field becomes a ROS parameter with the same name.
        for f in fields(FtgParams):
            self.declare_parameter(f.name, f.default)
        self.params = self._read_params()

        self.sub = self.create_subscription(
            LaserScan, self.get_parameter('scan_topic').value,
            self.on_scan, qos_profile_sensor_data)
        self.drive_pub = self.create_publisher(
            AckermannDriveStamped, self.get_parameter('drive_topic').value, 10)
        self.marker_pub = self.create_publisher(
            MarkerArray, self.get_parameter('marker_topic').value, 10)
        self.add_on_set_parameters_callback(self._on_param_change)

        self.last_scan_time = None
        self.timed_out = False
        self.create_timer(0.05, self.watchdog)          # 20 Hz

        self.times_ms = []
        self.get_logger().info(
            f"ftg ready: {self.get_parameter('scan_topic').value} -> "
            f"{self.get_parameter('drive_topic').value}; {self.params}")

    # ------------------------------------------------------------ parameters
    def _read_params(self):
        return FtgParams(**{f.name: type(f.default)(self.get_parameter(f.name).value)
                            for f in fields(FtgParams)})

    def _on_param_change(self, changes):
        from rcl_interfaces.msg import SetParametersResult
        names = {f.name for f in fields(FtgParams)}
        values = {f.name: getattr(self.params, f.name) for f in fields(FtgParams)}
        for c in changes:
            if c.name in names:
                values[c.name] = type(values[c.name])(c.value)
        new = FtgParams(**values)
        if new.aim_mode not in ('farthest', 'centre') or not (0 <= new.v_min <= new.v_max) \
                or not (0 < new.stop_dist < new.slow_dist) or new.max_steer <= 0 \
                or new.steer_mode not in ('angle', 'pursuit') or new.fill_unknown_max < 0 \
                or new.wheelbase <= 0 or new.pursuit_max_dist <= 0:
            return SetParametersResult(successful=False, reason='invalid FTG parameters')
        self.params = new
        self.get_logger().info(f'parameters now: {self.params}')
        return SetParametersResult(successful=True)

    # ------------------------------------------------------------ callbacks
    def on_scan(self, scan):
        t0 = time.perf_counter()
        self.last_scan_time = time.monotonic()
        if self.timed_out:
            self.get_logger().info('scan back, driving again')
            self.timed_out = False
        ranges = np.asarray(scan.ranges, dtype=float)
        out = ftg_step(ranges, scan.angle_min, scan.angle_increment, self.params)
        self.publish_drive(out.steer, out.speed, scan.header.stamp)
        self.marker_pub.publish(self._markers(scan, ranges, out))

        self.times_ms.append((time.perf_counter() - t0) * 1e3)
        if len(self.times_ms) >= 100:          # report every 100 scans
            self.get_logger().info(
                f'steer {out.steer:+.3f} rad, speed {out.speed:.2f} m/s, '
                f'closest ahead {out.closest:.2f} m; callback mean '
                f'{np.mean(self.times_ms):.2f} ms, max {np.max(self.times_ms):.2f} ms')
            self.times_ms.clear()

    def watchdog(self):
        if self.last_scan_time is None:
            return
        if time.monotonic() - self.last_scan_time > float(self.get_parameter('scan_timeout').value):
            if not self.timed_out:
                self.get_logger().warn('no scan -> publishing speed 0')
                self.timed_out = True
            self.publish_drive(0.0, 0.0, self.get_clock().now().to_msg())

    def publish_drive(self, steer, speed, stamp):
        msg = AckermannDriveStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = 'base_link'
        msg.drive.steering_angle = float(steer)
        msg.drive.speed = float(speed)
        self.drive_pub.publish(msg)

    # ------------------------------------------------------------ markers
    def _markers(self, scan, ranges, out):
        arr = MarkerArray()
        clear = Marker()
        clear.header = scan.header
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        if out.aim < 0:
            return arr
        pts = [(0, out.aim, Marker.SPHERE, (0.1, 0.9, 0.2)),
               (1, out.gap[0], Marker.CUBE, (0.2, 0.4, 1.0)),
               (2, out.gap[1], Marker.CUBE, (0.2, 0.4, 1.0))]
        for mid, i, kind, (r, g, b) in pts:
            d = ranges[i]
            d = self.params.max_range if not math.isfinite(d) else min(max(d, 0.0), self.params.max_range)
            a = scan.angle_min + i * scan.angle_increment
            m = Marker()
            m.header = scan.header
            m.ns = 'ftg'
            m.id = mid
            m.type = kind
            m.action = Marker.ADD
            m.pose.position.x = d * math.cos(a)
            m.pose.position.y = d * math.sin(a)
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 0.2
            m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, 0.9
            arr.markers.append(m)
        return arr


def main():
    # Handle Ctrl-C ourselves: with rclpy's default handler the context is already
    # shut down when we get here, and the final stop command cannot be published
    # (sim run 1, 1 Dec: "publisher's context is invalid").
    try:
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    except ImportError:
        rclpy.init()
    node = FtgNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:                                   # leave the car stopped
            # Publish stop for 0.3 s before shutting down: a single publish right
            # before destroy_node() was lost (sim run 3, 1 Dec: the Gym kept the last
            # command 0.83 m/s and the car hit the wall 3.8 s after Ctrl-C).
            for _ in range(6):
                node.publish_drive(0.0, 0.0, node.get_clock().now().to_msg())
                time.sleep(0.05)
            node.get_logger().info('stopped: published speed 0 for 0.3 s')
        except Exception as e:                 # context already gone: say so, don't crash
            print(f'ftg: could not publish final stop ({e})', file=sys.stderr)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
