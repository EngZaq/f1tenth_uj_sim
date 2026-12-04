#!/usr/bin/env python3
"""ROS 2 node: behaviour state machine (M6, N4). Same code in sim and on the car.

Two drivers run side by side and publish to their own topics; this node forwards ONE:
  local_planner  -> planner_cmd_topic (/planner/drive)   FOLLOW / AVOID / RETURN
  ftg            -> ftg_cmd_topic     (/ftg/drive)       FALLBACK
  nobody (speed 0)                                        STOP
Subscribes  /scan, /local_planner/status, the two command topics
Publishes   drive_topic (sim /drive, car /drive_shadow), /behavior/state (String)

Logic: behavior_core.BehaviorFSM (tested). Safety: the chosen driver's command must be
newer than cmd_timeout, else speed 0; a silent planner status counts as "pose and plan
lost" (-> FALLBACK after 0.3 s); no scan -> STOP; speed 0 for 0.3 s on Ctrl-C.

Run in the sim (after `uj`; simulator + obstacle detector running):
  python3 tools/behavior/local_planner_node.py --ros-args \
      --params-file config/behavior/local_planner_sim.yaml -p drive_topic:=/planner/drive
  python3 tools/behavior/ftg_node.py --ros-args \
      --params-file config/behavior/ftg_sim.yaml -p drive_topic:=/ftg/drive
  python3 tools/behavior/behavior_node.py --ros-args --params-file config/behavior/behavior_sim.yaml
"""
import sys
import time
from pathlib import Path as _P

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

sys.path.insert(0, str(_P(__file__).resolve().parent))
from behavior_core import BehaviorFSM, FsmParams, Inputs, parse_status, pick_command  # noqa: E402


class BehaviorNode(Node):

    def __init__(self):
        super().__init__('behavior')
        P = self.declare_parameter
        P('scan_topic', '/scan')
        P('status_topic', '/local_planner/status')
        P('planner_cmd_topic', '/planner/drive')
        P('ftg_cmd_topic', '/ftg/drive')
        P('drive_topic', '/drive')
        P('rate_hz', 20.0)
        P('scan_timeout', 0.25)
        P('status_timeout', 0.25)
        P('cmd_timeout', 0.2)
        P('pose_lost_time', 0.3)
        P('pose_back_time', 1.0)
        P('back_max_d', 0.30)
        P('blocked_time', 3.0)
        P('clear_time', 0.5)
        P('on_line_d', 0.10)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.g = g
        self.fsm = BehaviorFSM(FsmParams(
            pose_lost_time=float(g('pose_lost_time')), pose_back_time=float(g('pose_back_time')),
            back_max_d=float(g('back_max_d')), blocked_time=float(g('blocked_time')),
            clear_time=float(g('clear_time')), on_line_d=float(g('on_line_d'))), t0=time.monotonic())
        self.t_scan = self.t_status = None
        self.status = ''
        self.cmd = {'planner': (None, None), 'ftg': (None, None)}      # (msg, time)
        self.drive_pub = self.create_publisher(AckermannDriveStamped, g('drive_topic'), 10)
        self.state_pub = self.create_publisher(String, '/behavior/state', 10)
        self.create_subscription(LaserScan, g('scan_topic'), self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, g('status_topic'), self.on_status, 10)
        self.create_subscription(AckermannDriveStamped, g('planner_cmd_topic'),
                                 lambda m: self.on_cmd('planner', m), 10)
        self.create_subscription(AckermannDriveStamped, g('ftg_cmd_topic'), lambda m: self.on_cmd('ftg', m), 10)
        self.n_log = 0
        self.create_timer(1.0 / float(g('rate_hz')), self.step)
        self.get_logger().info(f'behavior ready: planner {g("planner_cmd_topic")}, ftg {g("ftg_cmd_topic")} '
                               f'-> {g("drive_topic")}')

    def on_scan(self, _msg):
        self.t_scan = time.monotonic()

    def on_status(self, msg):
        self.status, self.t_status = msg.data, time.monotonic()

    def on_cmd(self, who, msg):
        self.cmd[who] = (msg, time.monotonic())

    def age(self, t0):
        return None if t0 is None else time.monotonic() - t0

    def step(self):
        now = time.monotonic()
        scan_age, status_age = self.age(self.t_scan), self.age(self.t_status)
        fresh_status = status_age is not None and status_age <= float(self.g('status_timeout'))
        u = parse_status(self.status if fresh_status else '')
        inputs = Inputs(t=now, scan_ok=scan_age is not None and scan_age <= float(self.g('scan_timeout')),
                        pose_ok=u['pose_ok'], plan_ok=u['plan_ok'], offset=u['offset'], d=u['d'])
        n_before = len(self.fsm.log)
        state, source = self.fsm.step(inputs)
        for t, a, b, why in self.fsm.log[n_before:]:
            self.get_logger().info(f'{a} -> {b} ({why})')
        pick = pick_command(source, self.age(self.cmd['planner'][1]), self.age(self.cmd['ftg'][1]),
                            float(self.g('cmd_timeout')))
        out = AckermannDriveStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        if pick != 'zero':
            src = self.cmd[pick][0]
            out.header.frame_id = src.header.frame_id
            out.drive.speed, out.drive.steering_angle = src.drive.speed, src.drive.steering_angle
        self.drive_pub.publish(out)
        self.state_pub.publish(String(data=f'{state} source={pick}'))
        self.n_log += 1
        if self.n_log % int(float(self.g('rate_hz'))) == 0:
            self.get_logger().info(f'{state} source={pick} v={out.drive.speed:.2f} '
                                   f'steer={out.drive.steering_angle:+.3f}')

    def publish_stop(self):
        m = AckermannDriveStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        self.drive_pub.publish(m)


def main():
    try:
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    except ImportError:
        rclpy.init()
    node = BehaviorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            for _ in range(6):
                node.publish_stop()
                time.sleep(0.05)
            node.get_logger().info('stopped: published speed 0 for 0.3 s')
        except Exception as e:
            print(f'behavior: could not publish final stop ({e})', file=sys.stderr)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
