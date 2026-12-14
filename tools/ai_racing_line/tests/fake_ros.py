"""Minimal fake ROS 2 (rclpy + the message types used by gym/) for offline tests of the Gym tools' LOGIC.
It is not ROS: topics are in-process, time is a fake clock advanced by spin_once. What it checks: lap counting,
auto-stop (laps / stall / timeout), collisions, summary contents, the delay relay's hold time.
Install by calling install(); the test then imports the gym tool and drives it through FakeWorld."""
import sys
import types


class Clock:
    t = 1000.0


def monotonic():
    return Clock.t


class _Msg:
    def __init__(self, **kw):
        for k, v in kw.items():
            setattr(self, k, v)


def _ns(**kw):
    return types.SimpleNamespace(**kw)


class World:
    subs = {}
    pubs = {}
    timers = []
    published = {}
    hook = None          # called every spin_once tick before callbacks: hook(t)
    nodes = []

    @classmethod
    def reset(cls):
        cls.subs, cls.pubs, cls.timers, cls.published, cls.nodes = {}, {}, [], {}, []
        cls.hook = None
        Clock.t = 1000.0

    @classmethod
    def publish(cls, topic, msg):
        cls.published.setdefault(topic, []).append((Clock.t, msg))
        for cb in cls.subs.get(topic, []):
            cb(msg)


class _Logger:
    def info(self, s):
        print('[info]', s)

    def warn(self, s):
        print('[warn]', s)

    warning = warn

    def error(self, s):
        print('[error]', s)


class _Pub:
    def __init__(self, topic):
        self.topic = topic

    def publish(self, m):
        World.publish(self.topic, m)


class _Param:
    def __init__(self, v):
        self.value = v


class Node:
    def __init__(self, name):
        self._params = {}
        World.nodes.append(self)

    def create_subscription(self, typ, topic, cb, qos):
        World.subs.setdefault(topic, []).append(cb)

    def create_publisher(self, typ, topic, qos):
        return _Pub(topic)

    def create_timer(self, period, cb):
        World.timers.append([period, cb, Clock.t + period])

    def get_logger(self):
        return _Logger()

    def declare_parameter(self, k, v):
        self._params.setdefault(k, v)

    def get_parameter(self, k):
        return _Param(self._params[k])

    def get_clock(self):
        return _ns(now=lambda: _ns(to_msg=lambda: _ns(sec=int(Clock.t), nanosec=int((Clock.t % 1) * 1e9)),
                                   nanoseconds=int(Clock.t * 1e9)))

    def destroy_node(self):
        pass


_ok = [True]


def init(args=None):
    _ok[0] = True


def ok():
    return _ok[0]


def shutdown():
    _ok[0] = False


def spin_once(node, timeout_sec=0.05):
    Clock.t += 0.01
    if World.hook:
        World.hook(Clock.t)
    for tm in World.timers:
        if Clock.t >= tm[2]:
            tm[2] += tm[0]
            tm[1]()


def install(params=None):
    import time as _time
    _time.monotonic = monotonic
    rclpy = types.ModuleType('rclpy')
    rclpy.init, rclpy.ok, rclpy.shutdown, rclpy.spin_once = init, ok, shutdown, spin_once
    node_mod = types.ModuleType('rclpy.node')
    node_mod.Node = Node
    rclpy.node = node_mod
    sys.modules['rclpy'] = rclpy
    sys.modules['rclpy.node'] = node_mod
    for pkg, names in (('nav_msgs', ['Odometry']), ('std_msgs', ['Bool', 'Float32', 'String']),
                       ('ackermann_msgs', ['AckermannDriveStamped'])):
        m = types.ModuleType(pkg)
        mm = types.ModuleType(pkg + '.msg')
        for n in names:
            setattr(mm, n, type(n, (_Msg,), {}))
        m.msg = mm
        sys.modules[pkg] = m
        sys.modules[pkg + '.msg'] = mm
    if params:
        orig = Node.declare_parameter

        def dp(self, k, v):
            orig(self, k, params.get(k, v))
        Node.declare_parameter = dp


def odom(x, y, yaw, v):
    import math
    return _ns(pose=_ns(pose=_ns(position=_ns(x=x, y=y, z=0.0),
                                 orientation=_ns(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2)))),
               twist=_ns(twist=_ns(linear=_ns(x=v, y=0.0, z=0.0))))
