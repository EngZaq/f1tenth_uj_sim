#!/usr/bin/env python3
"""SIMULATION ONLY: adds the REAL car's actuation delay to the Gym, which has none.

The Gym car steers the instant a command arrives; the real car turns 0.26 s after the command (10 Dec, PP run
155250: drive command -> yaw rate, cross-correlation, Moatasem commit da2c55a). Without this, the Gym cannot test
whether a racing line is drivable by the delayed car.

  driver (remapped: -r /exploration/drive:=/pp/drive) -> /pp/drive -> [hold delay_s] -> /exploration/drive -> shim

Every command is re-published unchanged, delay_s after it arrived (steering AND speed delayed: the measured 0.26 s
is command -> motion of the whole chain). delay_s 0 = a plain pass-through (to check the relay itself changes nothing).

  python3 delay_relay.py --ros-args -p delay_s:=0.26 [-p steer_offset_rad:=0.03 -p play_rad:=0.03]

16 Dec, the real car's steering defects (SIMULATION ONLY, default 0 = off): play_rad = linkage play (the wheel only
follows the command once the play is taken up: backlash of width 2 x play_rad), steer_offset_rad = added to every
steering command (the car's drift on straights). 13 Dec bags: about +/-0.03 rad play, offsets -0.013..+0.039 rad.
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
            self.declare_parameter('steer_offset_rad', 0.0)
            self.declare_parameter('play_rad', 0.0)
            self.delay = float(self.get_parameter('delay_s').value)
            self.offset = float(self.get_parameter('steer_offset_rad').value)
            self.play = float(self.get_parameter('play_rad').value)
            if abs(self.offset) > 0.1 or not 0.0 <= self.play <= 0.1:
                raise SystemExit('steer_offset_rad / play_rad outside +/-0.1 / [0, 0.1] rad')
            self.wheel = 0.0
            if not 0.0 <= self.delay <= 1.0:
                raise SystemExit('delay_s %.3f outside [0, 1] s' % self.delay)
            self.q = collections.deque()
            self.pub = self.create_publisher(AckermannDriveStamped, self.get_parameter('out_topic').value, 10)
            self.create_subscription(AckermannDriveStamped, self.get_parameter('in_topic').value, self.on_cmd, 10)
            self.create_timer(0.002, self.tick)
            self.n = 0
            self.get_logger().warn('SIMULATION ONLY delay_relay: %s -> %s after %.3f s%s'
                                   % (self.get_parameter('in_topic').value, self.get_parameter('out_topic').value,
                                      self.delay, '' if not (self.offset or self.play) else
                                      ', car defects: steering offset %+.3f rad, play %.3f rad' % (self.offset,
                                                                                                    self.play)))

        def on_cmd(self, m):
            self.q.append((time.monotonic() + self.delay, m))

        def tick(self):
            now = time.monotonic()
            while self.q and self.q[0][0] <= now:
                m = self.q.popleft()[1]
                if self.offset or self.play:
                    u = m.drive.steering_angle
                    if u > self.wheel + self.play:
                        self.wheel = u - self.play
                    elif u < self.wheel - self.play:
                        self.wheel = u + self.play
                    m.drive.steering_angle = float(self.wheel + self.offset)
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
