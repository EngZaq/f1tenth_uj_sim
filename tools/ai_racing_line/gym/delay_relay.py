#!/usr/bin/env python3
"""SIMULATION ONLY: adds the REAL car's actuation delay to the Gym, which has none.

The Gym car steers the instant a command arrives; the real car turns 0.26 s after the command (10 Dec, PP run
155250: drive command -> yaw rate, cross-correlation, Moatasem commit da2c55a). Without this, the Gym cannot test
whether a racing line is drivable by the delayed car.

  driver (remapped: -r /exploration/drive:=/pp/drive) -> /pp/drive -> [hold delay_s] -> /exploration/drive -> shim

Every command is re-published unchanged, delay_s after it arrived (steering AND speed delayed: the measured 0.26 s
is command -> motion of the whole chain). delay_s 0 = a plain pass-through (to check the relay itself changes nothing).

  python3 delay_relay.py --ros-args -p delay_s:=0.26
"""
import collections
import time


def main():
    import rclpy
    from ackermann_msgs.msg import AckermannDriveStamped
    from rclpy.node import Node

    class DelayRelay(Node):
        def __init__(self):
            super().__init__('delay_relay')
            self.declare_parameter('delay_s', 0.26)
            self.declare_parameter('in_topic', '/pp/drive')
            self.declare_parameter('out_topic', '/exploration/drive')
            self.delay = float(self.get_parameter('delay_s').value)
            if not 0.0 <= self.delay <= 1.0:
                raise SystemExit('delay_s %.3f outside [0, 1] s' % self.delay)
            self.q = collections.deque()
            self.pub = self.create_publisher(AckermannDriveStamped, self.get_parameter('out_topic').value, 10)
            self.create_subscription(AckermannDriveStamped, self.get_parameter('in_topic').value, self.on_cmd, 10)
            self.create_timer(0.002, self.tick)
            self.n = 0
            self.get_logger().warn('SIMULATION ONLY delay_relay: %s -> %s after %.3f s'
                                   % (self.get_parameter('in_topic').value, self.get_parameter('out_topic').value,
                                      self.delay))

        def on_cmd(self, m):
            self.q.append((time.monotonic() + self.delay, m))

        def tick(self):
            now = time.monotonic()
            while self.q and self.q[0][0] <= now:
                m = self.q.popleft()[1]
                m.header.stamp = self.get_clock().now().to_msg()
                self.pub.publish(m)
                self.n += 1

    rclpy.init()
    node = DelayRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
