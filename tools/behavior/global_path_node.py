#!/usr/bin/env python3
"""ROS 2 node: global path + obstacles in Frenet coordinates (M4, N2).

Publishes   /global_path        nav_msgs/Path (frame `frame_id`, latched: late subscribers
                                such as Foxglove still get it). pose.position.z = speed (m/s)
                                so the speed profile travels with the path.
            /obstacles_sd       visualization_msgs/MarkerArray: one text label per obstacle,
                                "s=.. d=..", at the obstacle, in `frame_id`
Subscribes  /obstacles          visualization_msgs/MarkerArray from obstacle_detector
                                (cylinders in the scan frame); converted to `frame_id`
                                with TF, then to (s, d) along the path.

All maths is in frenet_core.py (tested). This file only does ROS and TF.

Run (after `uj`, simulator + obstacle detector running):
  python3 tools/behavior/global_path_node.py --ros-args \
      -p path_file:=$PWD/reference/generated/uj_technical_slam_01_registered.csv
Check against the sim boxes (placed by s, d along the CENTERLINE):
  python3 tools/behavior/global_path_node.py --ros-args \
      -p path_file:=$PWD/maps/uj_technical_loop_v1_centerline.csv
"""
import sys
from pathlib import Path as _P

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as PathMsg
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

sys.path.insert(0, str(_P(__file__).resolve().parent))
from frenet_core import load_path, transform_2d, xy_to_sd, yaw_from_quaternion  # noqa: E402

REPO = _P(__file__).resolve().parents[2]


class GlobalPathNode(Node):

    def __init__(self):
        super().__init__('global_path')
        self.declare_parameter('path_file', str(REPO / 'reference/generated/uj_technical_slam_01_registered.csv'))
        self.declare_parameter('speed_file', '')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('obstacles_topic', '/obstacles')
        self.declare_parameter('log_every', 30)          # log obstacles every N messages
        f = self.get_parameter('path_file').value
        sp = self.get_parameter('speed_file').value or None
        self.frame = self.get_parameter('frame_id').value
        self.path = load_path(f, sp)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.path_pub = self.create_publisher(PathMsg, '/global_path', latched)
        self.sd_pub = self.create_publisher(MarkerArray, '/obstacles_sd', 10)
        self.create_subscription(MarkerArray, self.get_parameter('obstacles_topic').value,
                                 self.on_obstacles, 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.n_msgs = 0
        self.publish_path()
        self.create_timer(1.0, self.publish_path)        # re-publish (cheap, 344 poses)
        self.get_logger().info(
            f'global_path ready: {_P(f).name}, {self.path.x.size} points, '
            f'{self.path.length:.2f} m, closed={self.path.closed}, frame {self.frame}')

    def publish_path(self):
        msg = PathMsg()
        msg.header.frame_id = self.frame
        msg.header.stamp = self.get_clock().now().to_msg()
        for x, y, h, v in zip(self.path.x, self.path.y, self.path.h, self.path.speed):
            p = PoseStamped()
            p.header = msg.header
            p.pose.position.x, p.pose.position.y = float(x), float(y)
            p.pose.position.z = 0.0 if np.isnan(v) else float(v)
            p.pose.orientation.z, p.pose.orientation.w = float(np.sin(h / 2)), float(np.cos(h / 2))
            msg.poses.append(p)
        self.path_pub.publish(msg)

    def on_obstacles(self, msg):
        pts = [m for m in msg.markers if m.action == Marker.ADD]
        out = MarkerArray()
        clear = Marker()
        clear.header.frame_id = self.frame
        clear.action = Marker.DELETEALL
        out.markers.append(clear)
        if not pts:
            self.sd_pub.publish(out)
            return
        src = pts[0].header.frame_id
        try:
            tf = self.tf_buffer.lookup_transform(self.frame, src, Time(), timeout=Duration(seconds=0.05))
        except TransformException as e:
            self.get_logger().warn(f'no TF {self.frame} <- {src}: {e}', throttle_duration_sec=2.0)
            return
        t, q = tf.transform.translation, tf.transform.rotation
        yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        lx = np.array([m.pose.position.x for m in pts])
        ly = np.array([m.pose.position.y for m in pts])
        mx, my = transform_2d(lx, ly, t.x, t.y, yaw)
        s, d = xy_to_sd(self.path, mx, my)
        for i, (x, y, si, di) in enumerate(zip(mx, my, s, d)):
            m = Marker()
            m.header.frame_id = self.frame
            m.header.stamp = msg.markers[0].header.stamp if msg.markers else m.header.stamp
            m.ns, m.id, m.type, m.action = 'obstacles_sd', i, Marker.TEXT_VIEW_FACING, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), 0.5
            m.pose.orientation.w = 1.0
            m.scale.z = 0.25
            m.color.r = m.color.g = m.color.b = m.color.a = 1.0
            m.text = f's={si:.2f} d={di:+.2f}'
            out.markers.append(m)
        self.sd_pub.publish(out)
        self.n_msgs += 1
        if self.n_msgs % int(self.get_parameter('log_every').value) == 0:
            self.get_logger().info('obstacles: ' + ', '.join(
                f's={si:.2f} m d={di:+.2f} m' for si, di in sorted(zip(s, d))))


def main():
    rclpy.init()
    node = GlobalPathNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
