#!/usr/bin/env python3
"""ROS 2 node: LiDAR scan -> obstacles. Same code in the simulator and on the car.

Subscribes  /scan        sensor_msgs/LaserScan
Publishes   /obstacles   visualization_msgs/MarkerArray
              one CYLINDER marker per obstacle, in the scan's frame
              (header copied from the scan), pose.position = centre,
              scale.x = scale.y = diameter. Planners read this topic;
              Foxglove/RViz draw it directly.

All detection logic is in obstacle_detector_core.py (no ROS there), so it can be
unit-tested. This file only converts ROS messages in and out.

Run (after `uj`, with the simulator running):
  python3 tools/behavior/obstacle_detector_node.py
With a parameter file:
  python3 tools/behavior/obstacle_detector_node.py --ros-args \
      --params-file config/behavior/obstacle_detector_sim.yaml
"""
import sys
import time
from dataclasses import fields
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray

sys.path.insert(0, str(Path(__file__).resolve().parent))
from obstacle_detector_core import DetectorParams, detect  # noqa: E402


class ObstacleDetectorNode(Node):

    def __init__(self):
        super().__init__('obstacle_detector')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('obstacles_topic', '/obstacles')
        self.declare_parameter('marker_height', 0.3)
        # Every DetectorParams field becomes a ROS parameter with the same name.
        for f in fields(DetectorParams):
            self.declare_parameter(f.name, f.default)
        self.params = self._read_params()

        # BEST_EFFORT subscriber: works with both RELIABLE (simulator) and
        # BEST_EFFORT (many real LiDAR drivers) publishers.
        self.sub = self.create_subscription(
            LaserScan, self.get_parameter('scan_topic').value,
            self.on_scan, qos_profile_sensor_data)
        self.pub = self.create_publisher(
            MarkerArray, self.get_parameter('obstacles_topic').value, 10)
        self.add_on_set_parameters_callback(self._on_param_change)

        self.times_ms = []
        self.get_logger().info(f'obstacle_detector ready: {self.params}')

    def _read_params(self):
        return DetectorParams(**{f.name: type(f.default)(self.get_parameter(f.name).value)
                                 for f in fields(DetectorParams)})

    def _on_param_change(self, changes):
        # Lets you tune live:  ros2 param set /obstacle_detector occlusion_margin 0.2
        from rcl_interfaces.msg import SetParametersResult
        names = {f.name for f in fields(DetectorParams)}
        values = {f.name: getattr(self.params, f.name) for f in fields(DetectorParams)}
        for c in changes:
            if c.name in names:
                values[c.name] = type(values[c.name])(c.value)
        self.params = DetectorParams(**values)
        self.get_logger().info(f'parameters now: {self.params}')
        return SetParametersResult(successful=True)

    def on_scan(self, scan):
        t0 = time.perf_counter()
        obstacles, _ = detect(np.asarray(scan.ranges, dtype=float),
                              scan.angle_min, scan.angle_increment,
                              scan.range_min, scan.range_max, self.params)
        self.pub.publish(self._markers(scan.header, obstacles))

        self.times_ms.append((time.perf_counter() - t0) * 1e3)
        if len(self.times_ms) >= 100:          # report every 100 scans
            self.get_logger().info(
                f'{len(obstacles)} obstacle(s); callback mean '
                f'{np.mean(self.times_ms):.2f} ms, max {np.max(self.times_ms):.2f} ms')
            self.times_ms.clear()

    def _markers(self, header, obstacles):
        out = MarkerArray()
        clear = Marker()
        clear.header = header
        clear.action = Marker.DELETEALL          # remove last scan's markers
        out.markers.append(clear)
        h = float(self.get_parameter('marker_height').value)
        for i, o in enumerate(obstacles):
            m = Marker()
            m.header = header
            m.ns = 'obstacles'
            m.id = i
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position.x = o.x
            m.pose.position.y = o.y
            m.pose.position.z = h / 2.0
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = 2.0 * o.radius
            m.scale.z = h
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.2, 0.1, 0.8
            out.markers.append(m)
        return out


def main():
    rclpy.init()
    node = ObstacleDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
