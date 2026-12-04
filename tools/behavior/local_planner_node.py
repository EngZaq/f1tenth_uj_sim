#!/usr/bin/env python3
"""ROS 2 node: local planner + path following (M5, N3). Same code in sim and on the car.

Subscribes  obstacles_topic  visualization_msgs/MarkerArray (obstacle_detector, scan frame)
            TF frame_id <- base_frame (car pose: sim = simulator TF, car = localization)
Publishes   drive_topic      ackermann_msgs/AckermannDriveStamped   sim /drive, car /drive_shadow
            /local_path      nav_msgs/Path (chosen path, frame_id)
            /local_planner/status  std_msgs/String (one line per cycle, for logs and the FSM)

Each cycle (rate_hz): pose from TF -> (s, d) on the global route -> plan() over the
confirmed obstacles (seen in 2 messages in a row) -> pure_pursuit on the chosen path ->
speed_command. All maths is in frenet_core / local_planner_core / follow_core (tested).
Safety: speed 0 when the pose (TF) or the obstacle topic is older than its timeout, or
when no candidate is free; speed 0 for 0.3 s on Ctrl-C. Decision 007.

Run in the sim (after `uj`; simulator, obstacle detector running; NOT ftg_node):
  python3 tools/behavior/local_planner_node.py --ros-args \
      --params-file config/behavior/local_planner_sim.yaml
"""
import math
import sys
import time
from pathlib import Path as _P

import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as PathMsg
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

sys.path.insert(0, str(_P(__file__).resolve().parent))
from follow_core import (EMPTY_MEMORY, confirm_obstacles, pure_pursuit,  # noqa: E402
                         remember_obstacles, speed_command, stitch_start)
from frenet_core import load_path, transform_2d, xy_to_sd, yaw_from_quaternion  # noqa: E402
from local_planner_core import PlannerParams, frenet_slope, plan  # noqa: E402

REPO = _P(__file__).resolve().parents[2]


class LocalPlannerNode(Node):

    def __init__(self):
        super().__init__('local_planner')
        P = self.declare_parameter
        P('path_file', str(REPO / 'reference/generated/uj_technical_slam_01_registered.csv'))
        P('speed_file', '')
        P('frame_id', 'map')
        P('base_frame', 'ego_racecar/base_link')
        P('obstacles_topic', '/obstacles')
        P('drive_topic', '/drive')
        P('rate_hz', 20.0)
        P('lookahead', 0.8)            # m, as the team's Pure Pursuit
        P('wheelbase', 0.33)           # m, sim; car 0.26 (team vehicle_params)
        P('max_steer', 0.4189)         # rad, sim; car 0.315 (decision 004)
        P('v_max', 1.0)                # m/s
        P('v_avoid', 0.6)              # m/s while off the racing line
        P('confirm_tol', 0.3)          # m, same obstacle in two messages
        P('obstacle_memory', 2.0)      # s, a confirmed box is kept this long after the detector drops it
        P('obstacle_inflate', 0.07)    # m added to the detector radius (its circle misses box corners)
        P('stitch_tol', 0.20)          # m, start the next plan on the previous one when the car is this close
        P('pose_timeout', 0.25)        # s
        P('obstacle_timeout', 0.5)     # s, detector silent -> stop
        P('half_width', 0.155)         # m
        P('margin', 0.10)              # m
        P('max_abs_d', 0.6)            # m
        P('hold', 1.0)                 # m
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.g = g
        self.frame, self.base = g('frame_id'), g('base_frame')
        pf = _P(g('path_file'))
        pf = pf if pf.is_absolute() else REPO / pf        # YAML paths are relative to the repo
        sp = g('speed_file')
        sp = (str(_P(sp) if _P(sp).is_absolute() else REPO / sp)) if sp else None
        self.path = load_path(str(pf), sp)
        self.pp = PlannerParams(max_steer=float(g('max_steer')), half_width=float(g('half_width')),
                                margin=float(g('margin')), max_abs_d=float(g('max_abs_d')),
                                hold=float(g('hold')), wheelbase=float(g('wheelbase')))
        self.pp_wheelbase = self.pp.wheelbase      # same value for feasibility and following

        self.drive_pub = self.create_publisher(AckermannDriveStamped, g('drive_topic'), 10)
        self.path_pub = self.create_publisher(PathMsg, '/local_path', 10)
        self.status_pub = self.create_publisher(String, '/local_planner/status', 10)
        self.create_subscription(MarkerArray, g('obstacles_topic'), self.on_obstacles, 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.prev_xy = (np.zeros(0), np.zeros(0))
        self.obs = (np.zeros(0), np.zeros(0), np.zeros(0))     # remembered, in Frenet: s, d, r
        self.mem = EMPTY_MEMORY                                  # remembered, map frame: x, y, r, t
        self.obs_time = None
        self.last_offset = 0.0
        self.prev_plan = (np.zeros(0), np.zeros(0))             # previous plan: s, d
        self.n = 0
        self.create_timer(1.0 / float(g('rate_hz')), self.step)
        self.get_logger().info(
            f'local_planner ready: {_P(g("path_file")).name}, {self.path.length:.2f} m, '
            f'base {self.base}, drive -> {g("drive_topic")}, max_steer {self.pp.max_steer}, '
            f'wheelbase {self.pp_wheelbase}, v_max {g("v_max")}')

    # ------------------------------------------------------------------ inputs
    def on_obstacles(self, msg):
        self.obs_time = now = time.monotonic()
        pts = [m for m in msg.markers if m.action == Marker.ADD]
        nx = ny = nr = np.zeros(0)
        if pts:
            try:
                tf = self.tf_buffer.lookup_transform(self.frame, pts[0].header.frame_id, Time(),
                                                     timeout=Duration(seconds=0.05))
            except TransformException as e:
                self.get_logger().warn(f'no TF for obstacles: {e}', throttle_duration_sec=2.0)
                return
            t, q = tf.transform.translation, tf.transform.rotation
            mx, my = transform_2d(np.array([m.pose.position.x for m in pts]),
                                  np.array([m.pose.position.y for m in pts]),
                                  t.x, t.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))
            # The detector's circle covers only the visible face and sits slightly toward
            # the car: the Gym run R3a passed 3-4 cm from a box planned at 10 cm (3 Dec).
            r = np.array([m.scale.x / 2.0 for m in pts]) + float(self.g('obstacle_inflate'))
            ok = confirm_obstacles(*self.prev_xy, mx, my, float(self.g('confirm_tol')))
            self.prev_xy = (mx, my)
            nx, ny, nr = mx[ok], my[ok], r[ok]
        else:
            self.prev_xy = (np.zeros(0), np.zeros(0))
        self.mem = remember_obstacles(self.mem, nx, ny, nr, now, float(self.g('obstacle_memory')),
                                      float(self.g('confirm_tol')))
        if self.mem[0].size:
            s, d = xy_to_sd(self.path, self.mem[0], self.mem[1])
            self.obs = (np.atleast_1d(s), np.atleast_1d(d), self.mem[2])
        else:
            self.obs = (np.zeros(0), np.zeros(0), np.zeros(0))

    def pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(self.frame, self.base, Time())
        except TransformException as e:
            self.get_logger().warn(f'no pose {self.frame} <- {self.base}: {e}', throttle_duration_sec=2.0)
            return None
        age = (self.get_clock().now() - Time.from_msg(tf.header.stamp)).nanoseconds * 1e-9
        if age > float(self.g('pose_timeout')):
            self.get_logger().warn(f'pose is {age:.2f} s old -> stop', throttle_duration_sec=2.0)
            return None
        t, q = tf.transform.translation, tf.transform.rotation
        return t.x, t.y, yaw_from_quaternion(q.x, q.y, q.z, q.w)

    # ------------------------------------------------------------------ cycle
    def step(self):
        self.n += 1
        now = self.get_clock().now().to_msg()
        p = self.pose()
        if p is None:
            return self.stop(now, 'NO_POSE')
        if self.obs_time is None or time.monotonic() - self.obs_time > float(self.g('obstacle_timeout')):
            return self.stop(now, 'NO_OBSTACLE_MSG')
        x, y, yaw = p
        s0, d0 = xy_to_sd(self.path, x, y)
        os_, od, orr = self.obs
        # Start on the previous plan when the car is close to it (stitching, F21), so a
        # shift keeps building up even while the car lags its path in a corner.
        d_start, slope, stitched = stitch_start(*self.prev_plan, s0, d0, frenet_slope(self.path, s0, yaw),
                                                self.path.length, self.path.closed, float(self.g('stitch_tol')))
        res = plan(self.path, s0, d_start, self.last_offset, os_, od, orr, self.pp, slope0=slope)
        if res.index < 0 and stitched:                 # the plan's start is blocked: try from the car
            res = plan(self.path, s0, d0, self.last_offset, os_, od, orr, self.pp,
                       slope0=frenet_slope(self.path, s0, yaw))
        if res.index < 0:
            self.prev_plan = (np.zeros(0), np.zeros(0))
            return self.stop(now, f'BLOCKED s={s0:.2f} d={d0:+.2f} n_obs={os_.size}')
        self.last_offset = res.offset
        self.prev_plan = (res.s, res.d)
        steer, _ = pure_pursuit(x, y, yaw, res.x, res.y, float(self.g('lookahead')),
                                self.pp_wheelbase, self.pp.max_steer)
        v_path = float(np.interp(s0 % self.path.length, self.path.s, self.path.speed)) \
            if np.isfinite(self.path.speed).all() else float('nan')
        # AVOID = a box offset is planned, or the car is still well off the line (> 0.25 m).
        # (0.10 m labelled normal corner-tracking error as AVOID and slowed the car, 4 Dec.)
        avoiding = abs(res.offset) > 1e-6 or abs(d0) > 0.25
        v = speed_command(v_path, float(self.g('v_max')), avoiding, float(self.g('v_avoid')))
        self.publish_drive(v, steer, now)
        self.publish_path(res, now)
        self.status(f'{"AVOID" if avoiding else "FOLLOW"} s={s0:.2f} d={d0:+.2f} '
                    f'offset={res.offset:+.2f} L={res.L:.0f} free={res.n_free} '
                    f'n_obs={os_.size} steer={steer:+.3f} v={v:.2f}')

    # ------------------------------------------------------------------ outputs
    def stop(self, stamp, why):
        self.publish_drive(0.0, 0.0, stamp)
        self.status(f'STOP {why}')

    def status(self, text):
        self.status_pub.publish(String(data=text))
        if self.n % int(float(self.g('rate_hz'))) == 0:      # log once a second
            self.get_logger().info(text)

    def publish_drive(self, v, steer, stamp):
        m = AckermannDriveStamped()
        m.header.stamp = stamp
        m.header.frame_id = self.base
        m.drive.speed, m.drive.steering_angle = float(v), float(steer)
        self.drive_pub.publish(m)

    def publish_path(self, res, stamp):
        msg = PathMsg()
        msg.header.frame_id, msg.header.stamp = self.frame, stamp
        for x, y in zip(res.x, res.y):
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.path_pub.publish(msg)


def main():
    try:
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    except ImportError:
        rclpy.init()
    node = LocalPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:                                   # leave the car stopped (as ftg_node)
            for _ in range(6):
                node.publish_drive(0.0, 0.0, node.get_clock().now().to_msg())
                time.sleep(0.05)
            node.get_logger().info('stopped: published speed 0 for 0.3 s')
        except Exception as e:
            print(f'local_planner: could not publish final stop ({e})', file=sys.stderr)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
