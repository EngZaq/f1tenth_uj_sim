#!/usr/bin/env python3
"""Gym stand-in for the car's mux side (S9, SIMULATION ONLY): lets the car's own behavior_driver.py
(~/f1tenth_uj_car tools/real_car_tests) drive the f1tenth Gym unchanged.

  /control/status    JSON {"mode": "AUTO_ACTIVE"} at 20 Hz      (the drivers only move in AUTO_ACTIVE)
  /exploration/drive -> /drive                                  (clamped to the car's caps; 0 if no command for
                                                                 command_ttl_s, as the mux's command TTL)
  TF car_map -> map (identity) at 50 Hz                         (the driver runs with map_frame:=car_map; during the
                                                                 pose fault this TF stops, so its pose goes stale ->
                                                                 POSE_STALE -> FTG fallback)
  /behavior_driver/status -> state changes printed + CSV (log_csv)

Pose fault: from fault_start_s to fault_start_s + fault_len_s, counted from the first moving command. -1 = off.
Not the team mux: no swept-path guard, no deadman (the Gym has nothing to hurt). The car-copy loop
(car_copy_run.py behavior) runs the team's real guard; this run checks the ROS node itself.

  python3 tools/behavior/car_contract_shim.py --ros-args -p fault_start_s:=20.0 -p log_csv:=/tmp/s9.csv
"""
import json
import math
import sys
import time


def clamp_drive(speed, steer, max_speed, max_left, max_right):
    """Car caps (+ = left steering); no reverse; non-finite -> 0."""
    if not (math.isfinite(speed) and math.isfinite(steer)):
        return 0.0, 0.0
    return max(0.0, min(max_speed, speed)), max(-max_right, min(max_left, steer))


def pose_published(t_since_move, fault_start, fault_len):
    """True when the car_map -> map TF is published (False inside the fault window)."""
    if fault_start < 0 or t_since_move is None:
        return True
    return not (fault_start <= t_since_move < fault_start + fault_len)


def main():
    import rclpy
    from ackermann_msgs.msg import AckermannDriveStamped
    from geometry_msgs.msg import TransformStamped
    from rclpy.node import Node
    from std_msgs.msg import String
    from tf2_ros import TransformBroadcaster

    class Shim(Node):
        def __init__(self):
            super().__init__('car_contract_shim')
            P = self.declare_parameter
            P('max_speed', 0.7)
            P('max_steer_left', 0.349)
            P('max_steer_right', 0.315)
            P('command_ttl_s', 0.25)
            P('fault_start_s', -1.0)
            P('fault_len_s', 6.0)
            P('log_csv', '')
            g = lambda n: self.get_parameter(n).value  # noqa: E731
            self.g = g
            self.drive_pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)
            self.status_pub = self.create_publisher(String, '/control/status', 10)
            self.create_subscription(AckermannDriveStamped, '/exploration/drive', self.on_cmd, 10)
            self.create_subscription(String, '/behavior_driver/status', self.on_status, 10)
            self.tfb = TransformBroadcaster(self)
            self.cmd, self.cmd_at, self.moving_since = None, None, None
            self.state, self.t0 = None, time.monotonic()
            self.log = open(g('log_csv'), 'w') if g('log_csv') else None
            if self.log:
                self.log.write('t,state,source,used,planner,planner_reason,speed,steer,pose_reason,offset\n')
            self.create_timer(0.05, self.tick)
            self.create_timer(0.02, self.tick_tf)
            self.get_logger().warn('SIMULATION ONLY car_contract_shim: AUTO_ACTIVE status, /exploration/drive -> /drive '
                                   '(caps %.2f m/s, left %.3f / right %.3f), TF car_map -> map, pose fault %s' % (
                                       g('max_speed'), g('max_steer_left'), g('max_steer_right'),
                                       'off' if g('fault_start_s') < 0 else '%.1f s for %.1f s after the first move'
                                       % (g('fault_start_s'), g('fault_len_s'))))

        def on_cmd(self, msg):
            self.cmd, self.cmd_at = (msg.drive.speed, msg.drive.steering_angle), time.monotonic()
            if self.moving_since is None and msg.drive.speed > 0.05:
                self.moving_since = self.cmd_at

        def on_status(self, msg):
            try:
                st = json.loads(msg.data)
            except ValueError:
                return
            t = time.monotonic() - self.t0
            if st.get('state') != self.state:
                self.get_logger().warn('t %.2f s: state %s -> %s (source %s, planner %s / %s, pose %s)' % (
                    t, self.state, st.get('state'), st.get('source'), st.get('planner'), st.get('planner_reason'),
                    st.get('pose_reason')))
                self.state = st.get('state')
            if self.log:
                self.log.write('%.3f,%s,%s,%s,%s,%s,%s,%s,%s,%s\n' % (
                    t, st.get('state'), st.get('source'), st.get('used'), st.get('planner'), st.get('planner_reason'),
                    st.get('speed'), st.get('steer'), st.get('pose_reason'), st.get('offset')))

        def tick(self):
            g = self.g
            self.status_pub.publish(String(data=json.dumps(dict(mode='AUTO_ACTIVE', source='car_contract_shim'))))
            fresh = self.cmd_at is not None and time.monotonic() - self.cmd_at <= g('command_ttl_s')
            v, d = clamp_drive(*(self.cmd if fresh else (0.0, 0.0)), g('max_speed'), g('max_steer_left'),
                               g('max_steer_right'))
            m = AckermannDriveStamped()
            m.header.stamp = self.get_clock().now().to_msg()
            m.drive.speed, m.drive.steering_angle = float(v), float(d)
            self.drive_pub.publish(m)

        def tick_tf(self):
            ts = None if self.moving_since is None else time.monotonic() - self.moving_since
            if not pose_published(ts, self.g('fault_start_s'), self.g('fault_len_s')):
                return
            tf = TransformStamped()
            tf.header.stamp = self.get_clock().now().to_msg()
            tf.header.frame_id, tf.child_frame_id = 'car_map', 'map'
            tf.transform.rotation.w = 1.0
            self.tfb.sendTransform(tf)

    rclpy.init()
    node = Shim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            for _ in range(6):
                m = AckermannDriveStamped()
                node.drive_pub.publish(m)
                time.sleep(0.05)
        except Exception as e:  # noqa: BLE001
            print('shim: final stop not sent (%s)' % e, file=sys.stderr)
        if node.log:
            node.log.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
