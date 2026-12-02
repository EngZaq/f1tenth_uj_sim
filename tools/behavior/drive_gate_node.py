#!/usr/bin/env python3
"""ROS 2 node: drive_gate (S0.3). The only way an autonomy command reaches /drive.

Subscribes  joy_topic   sensor_msgs/Joy                       (default /joy)
            auto_topic  ackermann_msgs/AckermannDriveStamped  (default /drive_auto)
Publishes   out_topic   ackermann_msgs/AckermannDriveStamped  (default /drive)
            /drive_gate/state  std_msgs/String  ("forward" / "stop" / "silent")

Every 20 ms (50 Hz), drive_gate_core.DriveGate decides:
  manual deadman held                       -> silent (joy_teleop drives)
  autonomy button held + command < 0.2 s old -> forward (clamped)
  autonomy just ended (released / planner dead / joystick lost) -> stop for 0.3 s, then silent

Sim test without a joystick (fake the button with a 20 Hz /joy message):
  ros2 topic pub -r 20 /joy sensor_msgs/msg/Joy "{buttons: [0,0,0,0,1,0]}"
"""
import sys
from dataclasses import fields
from pathlib import Path

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import String

sys.path.insert(0, str(Path(__file__).resolve().parent))
from drive_gate_core import FORWARD, SILENT, DriveGate, GateParams  # noqa: E402


class DriveGateNode(Node):

    def __init__(self):
        super().__init__('drive_gate')
        self.declare_parameter('joy_topic', '/joy')
        self.declare_parameter('auto_topic', '/drive_auto')
        self.declare_parameter('out_topic', '/drive')
        for f in fields(GateParams):
            self.declare_parameter(f.name, f.default)
        p = GateParams(**{f.name: type(f.default)(self.get_parameter(f.name).value)
                          for f in fields(GateParams)})
        self.gate = DriveGate(p)

        self.create_subscription(Joy, self.get_parameter('joy_topic').value, self.on_joy, 10)
        self.create_subscription(AckermannDriveStamped, self.get_parameter('auto_topic').value,
                                 self.on_auto, 10)
        self.pub = self.create_publisher(AckermannDriveStamped,
                                         self.get_parameter('out_topic').value, 10)
        self.state_pub = self.create_publisher(String, '/drive_gate/state', 10)
        self.last_action = None
        self.create_timer(0.02, self.tick)
        self.get_logger().info(
            f"drive_gate ready: {self.get_parameter('auto_topic').value} -> "
            f"{self.get_parameter('out_topic').value} while button {p.auto_button} held; {p}")

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_joy(self, msg):
        self.gate.on_joy(self.now(), msg.buttons)

    def on_auto(self, msg):
        self.gate.on_cmd(self.now(), msg.drive.speed, msg.drive.steering_angle)

    def tick(self):
        action, (v, d) = self.gate.step(self.now())
        if action != SILENT:
            out = AckermannDriveStamped()
            out.header.stamp = self.get_clock().now().to_msg()
            out.header.frame_id = 'base_link'
            out.drive.speed = float(v)
            out.drive.steering_angle = float(d)
            self.pub.publish(out)
        if action != self.last_action:
            self.get_logger().info(f'gate: {action}' + (f' (speed {v:.2f}, steer {d:+.3f})'
                                                        if action == FORWARD else ''))
            self.last_action = action
        self.state_pub.publish(String(data=action))


def main():
    rclpy.init()
    node = DriveGateNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
