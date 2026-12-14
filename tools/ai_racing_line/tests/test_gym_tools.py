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
    assert len(r.stdout.strip().splitlines()) == 28, r.stdout
    with tempfile.TemporaryDirectory() as d:
        r = subprocess.run([sys.executable, str(AI / 'gym/run_gym_suite.py'), '--dry-run', '--out', d,
                            '--only', 'G2-C-ga-delay'], capture_output=True, text=True, check=True)
        assert 'delay_s:=0.260' in r.stdout and '-r /exploration/drive:=/pp/drive' in r.stdout \
            and 'open_foxglove:=false' in r.stdout and 'pp_sim_fast.py' in r.stdout \
            and 'ROS_LOCALHOST_ONLY=1' in r.stdout, r.stdout
        r = subprocess.run([sys.executable, str(AI / 'gym/run_gym_suite.py'), '--dry-run', '--out', d,
                            '--only', 'F-C-formula-speeds-delay'], capture_output=True, text=True, check=True)
        assert '--speed-csv' in r.stdout and 'ga_formula_line_C_3mps_lat1p5_speed.csv' in r.stdout \
            and 'pp_sim_fast.py' in r.stdout, r.stdout
    print('OK run_gym_suite: 28 runs listed, dry-run commands complete (incl. race-car speed file)')


if __name__ == '__main__':
    fake_ros.install()
    test_logger_laps()
    test_logger_stall()
    test_logger_collisions()
    test_relay()
    test_compare()
    test_suite_cli()
    print('ALL GYM TOOL TESTS PASSED')
