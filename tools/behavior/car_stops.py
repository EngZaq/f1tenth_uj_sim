#!/usr/bin/env python3
"""Stops of one real-car run (read-only). Usage, on the Jetson:
  cd ~/f1tenth_uj && source /opt/ros/humble/setup.bash && source install/setup.bash
  python3 /tmp/car_stops.py            # newest run
  python3 /tmp/car_stops.py <run dir>  # a given run
"""
import bisect
import glob
import json
import os
import sys

sys.path.insert(0, os.path.expanduser('~/f1tenth_uj/tools/real_car_tests'))
from analyze import read_bag  # noqa: E402

run = sys.argv[1] if len(sys.argv) > 1 else sorted(
    glob.glob(os.path.expanduser('~/f1tenth_hw_evidence/real_car_tests/*/')), key=os.path.getmtime)[-1]
print('run:', run)
bag = os.path.dirname(glob.glob(os.path.join(run, '**/metadata.yaml'), recursive=True)[0])
data = read_bag(bag)
st = data.get('/control/status', [])
drs = [(t, json.loads(m.data)) for t, m in data.get('/reactive_driver/status', [])]
dt = [t for t, _ in drs]
print('driver mode:', sorted(set(str(x.get('mode')) for _, x in drs)),
      '| speed', sorted(set(str(x.get('speed_param')) for _, x in drs)))
t0, prev, n, act = st[0][0], None, 0, 0.0
print('  t[s]  path_reason           obst_m  blk   steer | FTG aim_deg  gap_deg          closest_m')
for i, (t, m) in enumerate(st):
    s = json.loads(m.data)
    p = s.get('swept_path') or {}
    if s['mode'] == 'AUTO_ACTIVE' and i:
        act += t - st[i - 1][0]
    if s['mode'] == 'STOP' and prev == 'AUTO_ACTIVE':
        j = bisect.bisect_right(dt, t) - 1
        inf = drs[j][1].get('info', {}) if j >= 0 else {}
        real = str(p.get('reason', '')).startswith('MEASURED')
        n += real
        print('%6.1f  %-21s %6s  %3s  %6s | %8s  %-16s %s%s' % (
            t - t0, str(p.get('reason'))[:21], p.get('nearest_obstacle_m'), p.get('blocking_return_count'),
            p.get('steer_rad'), inf.get('aim_deg'), inf.get('gap_deg'), inf.get('closest_m'),
            '' if real else '   <- R1 release / not an obstacle'))
    prev = s['mode']
print('real obstacle stops: %d | driving time %.0f s | %.1f per minute' % (n, act, 60.0 * n / max(act, 1.0)))
