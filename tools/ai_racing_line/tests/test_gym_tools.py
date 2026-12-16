#!/usr/bin/env python3
"""Offline tests of the Gym tools' logic (no ROS needed; fake_ros.py stands in for rclpy).

  python3 tools/ai_racing_line/tests/test_gym_tools.py

1. lap_logger: a fake car drives the line at constant speed -> lap times = line length / speed (to the 0.05 s tick),
   auto-stop after --laps, summary fields; XTE / clearance from a known sideways offset.
2. lap_logger: the car stops mid-lap (as when PP stops publishing) -> status dnf_stalled.
3. lap_logger: collisions counted on rising edges.
4. delay_relay: every command comes out delay_s later, unchanged and in order.
5. compare_runs: verdicts / prediction check on made-up summaries.
6. run_gym_suite: --list and --dry-run produce the 15 runs and their commands.
7. mpc.py node: drives the Gym car model (mpc.GymCar, 0.25 s delay in between) around the hall line through the
   node's real ROS callbacks; waits while not AUTO_ACTIVE; stops publishing when the car is moved 1 m off the line.
"""
import importlib
import json
import math
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
AI = HERE.parent
REPO = AI.parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(AI))
sys.path.insert(0, str(AI / 'gym'))
import fake_ros  # noqa: E402

LINE = AI / 'results_gym_technical/ga_line_B_cap_1p5.csv'
MAP = REPO / 'maps/uj_technical_loop_v1.yaml'


def drive_logger(argv, speed, offset=0.0, stop_after_s=None, collide_at=(), t_max=400.0):
    fake_ros.World.reset()
    ln = np.genfromtxt(LINE, delimiter=',', names=True)
    X, Y, YAW, S = (np.asarray(ln[c], float) for c in ('x', 'y', 'yaw', 's'))
    seg = np.hypot(np.diff(np.append(X, X[0])), np.diff(np.append(Y, Y[0])))
    L = seg.sum()
    st = dict(s=0.0, t_last=None, t0=None, coll=False)

    def hook(t):
        if st['t0'] is None:
            st['t0'] = t
        dt = 0.0 if st['t_last'] is None else t - st['t_last']
        st['t_last'] = t
        v = speed if (stop_after_s is None or t - st['t0'] < stop_after_s) else 0.0
        st['s'] = (st['s'] + v * dt) % L
        i = int(np.searchsorted(S, st['s'], side='right') - 1)
        f = (st['s'] - S[i]) / max(seg[i], 1e-9)
        j = (i + 1) % len(X)
        x = X[i] + f * (X[j] - X[i]) - offset * math.sin(YAW[i])
        y = Y[i] + f * (Y[j] - Y[i]) + offset * math.cos(YAW[i])
        fake_ros.World.publish('/ego_racecar/odom', fake_ros.odom(x, y, YAW[i], v))
        c = any(a <= t - st['t0'] < b for a, b in collide_at)
        if c != st['coll']:
            st['coll'] = c
        fake_ros.World.publish('/ego_racecar/collision', fake_ros._Msg(data=c))
        if t - st['t0'] > t_max:
            fake_ros.shutdown()
    fake_ros.World.hook = hook
    sys.argv = ['lap_logger.py'] + argv
    import lap_logger
    importlib.reload(lap_logger)
    lap_logger.main()
    return L


def test_logger_laps():
    with tempfile.TemporaryDirectory() as d:
        L = drive_logger(['--line', str(LINE), '--map', str(MAP), '--out', d, '--laps', '4'], speed=1.5, offset=0.05)
        s = json.loads((Path(d) / 'summary.json').read_text())
        exp = L / 1.5
        assert s['status'] == 'finished' and s['laps'] == 4, s
        for t in s['lap_times_s'][1:]:
            assert abs(t - exp) < 0.08, (t, exp)
        assert abs(s['xte_max_m'] - 0.05) < 0.01, s['xte_max_m']
        assert s['collisions'] == 0 and s['clearance_front_min_m'] > 0.3, s
        print(f'OK laps: {s["lap_times_s"]} (expected {exp:.2f} s), xte {s["xte_max_m"]}')


def test_logger_stall():
    with tempfile.TemporaryDirectory() as d:
        drive_logger(['--line', str(LINE), '--map', str(MAP), '--out', d, '--laps', '7', '--stall', '8'],
                     speed=3.0, stop_after_s=30.0)
        s = json.loads((Path(d) / 'summary.json').read_text())
        assert s['status'] == 'dnf_stalled' and s['laps'] < 7, s
        print(f'OK stall: status {s["status"]}, laps {s["laps"]}')


def test_logger_collisions():
    with tempfile.TemporaryDirectory() as d:
        drive_logger(['--line', str(LINE), '--map', str(MAP), '--out', d, '--laps', '3'], speed=3.0,
                     collide_at=((5.0, 5.5), (12.0, 12.2), (12.5, 13.0)))
        s = json.loads((Path(d) / 'summary.json').read_text())
        assert s['collisions'] == 3, s['collisions']
        print('OK collisions: 3 counted')


def test_relay():
    fake_ros.World.reset()
    fake_ros.install(params={'delay_s': 0.26})
    import delay_relay
    importlib.reload(delay_relay)
    sent = []

    def hook(t):
        if len(sent) < 50 and (not sent or t - sent[-1][0] >= 0.05 - 1e-9):
            m = fake_ros.sys.modules['ackermann_msgs.msg'].AckermannDriveStamped(
                header=fake_ros._ns(stamp=None), drive=fake_ros._ns(speed=float(len(sent)), steering_angle=0.0))
            sent.append((t, m.drive.speed))
            fake_ros.World.publish('/pp/drive', m)
        if t > 1000.0 + 4.0:
            fake_ros.shutdown()
    fake_ros.World.hook = hook
    import rclpy

    orig = rclpy.spin_once

    def spin(node, timeout_sec=None):
        while rclpy.ok():
            orig(node)
    rclpy.spin = spin
    delay_relay.main()
    out = fake_ros.World.published.get('/exploration/drive', [])
    assert len(out) == len(sent) == 50, (len(out), len(sent))
    lags = [to - ts for (ts, _), (to, _) in zip(sent, out)]
    assert all(abs(x - 0.26) <= 0.0125 for x in lags), (min(lags), max(lags))
    assert [m.drive.speed for _, m in out] == [v for _, v in sent]
    print(f'OK relay: 50 commands, delay {min(lags):.3f}-{max(lags):.3f} s, order kept')
    # 16 Dec: car defects in the relay: offset + play (backlash)
    fake_ros.World.reset()
    fake_ros.install(params={'delay_s': 0.26, 'steer_offset_rad': 0.03, 'play_rad': 0.02})
    importlib.reload(delay_relay)
    steer = [0.0, 0.01, 0.05, 0.04, 0.03, -0.01, -0.02, 0.0]
    want = [0.03, 0.03, 0.06, 0.06, 0.06, 0.04, 0.03, 0.03]       # wheel = backlash(cmd, 0.02) + 0.03
    k = []

    def hook2(t):
        if len(k) < len(steer):
            m = fake_ros.sys.modules['ackermann_msgs.msg'].AckermannDriveStamped(
                header=fake_ros._ns(stamp=None), drive=fake_ros._ns(speed=1.0, steering_angle=steer[len(k)]))
            k.append(t)
            fake_ros.World.publish('/pp/drive', m)
        elif t > k[-1] + 0.5:
            fake_ros.shutdown()
    fake_ros.World.hook = hook2
    import rclpy as rclpy2
    orig2 = rclpy2.spin_once

    def spin2(node, timeout_sec=None):
        while rclpy2.ok():
            orig2(node)
    rclpy2.spin = spin2
    delay_relay.main()
    got = [round(m.drive.steering_angle, 4) for _, m in fake_ros.World.published.get('/exploration/drive', [])]
    assert got == want, got
    print('OK relay defects: steering offset +0.03 rad and play 0.02 rad applied as backlash + offset')


def test_compare():
    with tempfile.TemporaryDirectory() as d:
        mk = [('G2-C-ga-delay', dict(status='dnf_stalled', laps=1, collisions=0, xte_max_m=0.45),
               'FAIL: XTE > 0.4 m', 'FAIL', 'yes'),
              ('G2-C-tum-comp', dict(status='finished', laps=7, collisions=0, xte_max_m=0.18,
                                     clearance_front_min_m=0.33, flying_lap_mean_s=15.1, pp_stop_reason_ticks={}),
               'clean', 'clean', 'yes'),
              ('G3-C-dga-delay', dict(status='finished', laps=7, collisions=1, xte_max_m=0.2,
                                      clearance_front_min_m=0.3), 'clean', 'FAIL', 'NO'),
              ('G2-B-ga-nodelay', dict(status='stopped_by_user', laps=0), 'clean', 'stopped', '-')]
        for n, s, p, _, _ in mk:
            (Path(d) / n).mkdir()
            (Path(d) / n / 'summary.json').write_text(json.dumps(dict(s, run=n, predict=p)))
        subprocess.run([sys.executable, str(AI / 'gym/compare_runs.py'), d], check=True, capture_output=True)
        rows = {r['run']: r for r in json.loads((Path(d) / 'results.json').read_text())}
        for n, _, _, v, h in mk:
            assert rows[n]['verdict'] == v and rows[n]['prediction_held'] == h, (n, rows[n])
        assert (Path(d) / 'RESULTS.md').exists()
        from compare_runs import plotting_available
        if plotting_available():
            assert (Path(d) / 'results.png').exists()
        else:
            print('   (matplotlib does not import here: results.png skipped, as designed)')
        print('OK compare_runs: verdicts and prediction checks')


def test_suite_cli():
    r = subprocess.run([sys.executable, str(AI / 'gym/run_gym_suite.py'), '--list'], capture_output=True, text=True,
                       check=True)
    assert len(r.stdout.strip().splitlines()) == 46, r.stdout
    with tempfile.TemporaryDirectory() as d:
        r = subprocess.run([sys.executable, str(AI / 'gym/run_gym_suite.py'), '--dry-run', '--out', d,
                            '--only', 'G2-C-ga-delay'], capture_output=True, text=True, check=True)
        assert 'delay_s:=0.260' in r.stdout and '-r /exploration/drive:=/pp/drive' in r.stdout \
            and 'open_foxglove:=false' in r.stdout and 'pp_sim_fast.py' in r.stdout \
            and 'unset ROS_LOCALHOST_ONLY; export CYCLONEDDS_URI=' in r.stdout, r.stdout
        r = subprocess.run([sys.executable, str(AI / 'gym/run_gym_suite.py'), '--dry-run', '--out', d,
                            '--only', 'F-C-formula-speeds-delay'], capture_output=True, text=True, check=True)
        assert '--speed-csv' in r.stdout and 'ga_formula_line_C_3mps_lat1p5_speed.csv' in r.stdout \
            and 'pp_sim_fast.py' in r.stdout, r.stdout
        r = subprocess.run([sys.executable, str(AI / 'gym/run_gym_suite.py'), '--dry-run', '--out', d,
                            '--only', 'M-F-mpc'], capture_output=True, text=True, check=True)
        assert 'mpc.py node' in r.stdout and 'ga_formula_line_F_max_gym_speed.csv' in r.stdout \
            and '-r /exploration/drive:=/pp/drive' in r.stdout and 'max_speed:=8.00' in r.stdout, r.stdout
    print('OK run_gym_suite: 46 runs listed, dry-run commands complete (race-car speed file, MPC node)')



def test_mpc_node():
    """The MPC node's ROS side (status gate, TF pose, odom twist, stop rule) around the offline Gym car."""
    fake_ros.World.reset()
    fake_ros.install()
    import mpc
    line = AI / 'results_formula/tum_line_E_3mps_lat5.csv'
    ln = mpc.Line(line)
    car = mpc.GymCar(ln.x[0], ln.y[0], ln.yaw[0])
    ns = fake_ros._ns
    class AK:
        def __init__(self):
            self.header, self.drive = ns(stamp=None, frame_id=''), ns(speed=0.0, steering_angle=0.0)
    sys.modules['ackermann_msgs.msg'].AckermannDriveStamped = AK
    tf2 = type(sys)('tf2_ros')

    class TransformException(Exception):
        pass

    class Buffer:
        def lookup_transform(self, a, b, t):
            x, y, th = car.pose
            st = ns(sec=int(fake_ros.Clock.t), nanosec=int((fake_ros.Clock.t % 1) * 1e9))
            return ns(header=ns(stamp=st), transform=ns(translation=ns(x=x, y=y, z=0.0),
                                                        rotation=ns(x=0.0, y=0.0, z=math.sin(th / 2), w=math.cos(th / 2))))
    tf2.Buffer, tf2.TransformListener, tf2.TransformException = Buffer, lambda *a: None, TransformException
    sys.modules['tf2_ros'] = tf2
    rt = type(sys)('rclpy.time')
    rt.Time = lambda *a, **k: None
    sys.modules['rclpy.time'] = rt
    pipe, laps, k_prev, st = [], [], 0, dict(cmd=(0.0, 0.0), auto_from=1001.0, moved=False, t_move=None)
    fake_ros.World.subs.clear()

    def on_cmd(m):
        st['cmd'] = (m.drive.steering_angle, m.drive.speed)
    import rclpy
    orig = rclpy.spin_once

    def spin(node, timeout_sec=None):
        fake_ros.World.subs.setdefault('/exploration/drive', []).append(on_cmd)
        while rclpy.ok():
            orig(node)
    rclpy.spin = spin
    t0 = fake_ros.Clock.t
    published_before_auto = []

    def hook(t):
        nonlocal k_prev
        if t >= st['auto_from']:
            fake_ros.World.publish('/control/status', fake_ros._Msg(data='{"mode": "AUTO_ACTIVE"}'))
        elif fake_ros.World.published.get('/exploration/drive'):
            published_before_auto.append(t)
        pipe.append(st['cmd'])
        steer, speed = pipe.pop(0) if len(pipe) > 25 else (0.0, 0.0)
        car.step(steer, speed)
        b = car.s[6]
        fake_ros.World.publish('/ego_racecar/odom', ns(twist=ns(twist=ns(
            linear=ns(x=car.v * math.cos(b), y=car.v * math.sin(b), z=0.0), angular=ns(x=0.0, y=0.0, z=car.s[5])))))
        k = ln.nearest(*car.pose[:2])
        if k < k_prev and k_prev - k > ln.n / 2:
            laps.append(t)
        k_prev = k
        if len(laps) >= 3 and not st['moved']:          # 2 full laps after the start: move the car 1 m sideways
            st['moved'], st['t_move'] = True, t
            car.s[0] += -math.sin(car.s[4]) * 1.0
            car.s[1] += math.cos(car.s[4]) * 1.0
        if t - t0 > 60 or (st['t_move'] and t - st['t_move'] > 1.0):
            fake_ros.shutdown()
    fake_ros.World.hook = hook
    sys.argv = ['mpc.py', 'node']
    fake_ros.Node.declare_parameter = (lambda orig: (lambda self, k, v: orig(self, k, dict(
        path_csv=str(line), v_max_mps=4.0, a_lat_mps2=4.0, a_accel_mps2=4.0, a_brake_mps2=4.0, delay_s=0.25).get(k, v)
    )))(fake_ros.Node.declare_parameter)
    mpc.node([])
    out = fake_ros.World.published.get('/exploration/drive', [])
    status = [m.data for _, m in fake_ros.World.published.get('/mpc/status', [])]
    xte = [abs(m.data) for t, m in fake_ros.World.published.get('/mpc/xte', []) if not st['t_move'] or t < st['t_move']]
    after = [t for t, _ in out if t > st['t_move'] + 0.1]
    assert not published_before_auto and status[0] == 'WAIT_AUTO', status[:3]
    assert len(laps) >= 3, laps
    assert max(xte) < 0.35, max(xte)
    assert 'XTE_TOO_LARGE' in status and not after, (status[-3:], len(after))
    lap = laps[2] - laps[1]
    print(f'OK mpc node: lap {lap:.2f} s at up to {max(m.drive.speed for _, m in out):.1f} m/s, XTE max {max(xte):.3f} m, '
          f'waited for AUTO_ACTIVE, stopped publishing 1 m off the line')

if __name__ == '__main__':
    fake_ros.install()
    test_logger_laps()
    test_logger_stall()
    test_logger_collisions()
    test_relay()
    test_compare()
    test_suite_cli()
    test_mpc_node()
    print('ALL GYM TOOL TESTS PASSED')
