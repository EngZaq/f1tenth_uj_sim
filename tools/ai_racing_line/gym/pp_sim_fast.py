#!/usr/bin/env python3
"""SIMULATION ONLY: run the car's pure_pursuit_driver.py UNCHANGED, with its speed ceiling raised for the Gym.

The car file caps every speed parameter at SPEED_CEILING = 1.5 m/s (= the mux ceiling; the real limit on the car).
To test the GA line at 2-3 m/s in the Gym, this wrapper imports the car's module, raises that ONE constant in memory
and starts its node. The car file on disk is not touched, and this file must never run on the car.

  python3 pp_sim_fast.py --car-repo ~/f1tenth_uj_car --ceiling 3.5 [--wheelbase 0.33] [--speed-csv F] --ros-args -p path_csv:=... -p v_max_mps:=3.0 ...
"""
import sys
from pathlib import Path


def main():
    argv = sys.argv[1:]
    car = Path('~/f1tenth_uj_car').expanduser()
    ceiling = 3.5
    wheelbase = None
    speed_csv = None
    rest = []
    i = 0
    while i < len(argv):
        if argv[i] == '--car-repo':
            car = Path(argv[i + 1]).expanduser()
            i += 2
        elif argv[i] == '--wheelbase':
            wheelbase = float(argv[i + 1])
            i += 2
        elif argv[i] == '--speed-csv':
            speed_csv = Path(argv[i + 1]).expanduser()
            i += 2
        elif argv[i] == '--ceiling':
            ceiling = float(argv[i + 1])
            i += 2
        else:
            rest.append(argv[i])
            i += 1
    if ceiling > 9.0:
        raise SystemExit('ceiling %.1f m/s: refused (> 9 m/s)' % ceiling)
    sys.path.insert(0, str(car / 'tools/real_car_tests'))
    import pure_pursuit_driver as pp
    print('SIMULATION ONLY: pure_pursuit_driver from %s, SPEED_CEILING %.2f -> %.2f m/s'
          % (pp.__file__, pp.SPEED_CEILING, ceiling), flush=True)
    pp.SPEED_CEILING = ceiling
    if wheelbase is not None:
        # The Gym car's wheelbase is 0.33 m (f1tenth_gym 'f1tenth' params: lf + lr), the real car's 0.26 m. PP reads
        # its wheelbase from the car's vehicle_params.yaml; this tells it the GYM car's value instead (sim only),
        # to test whether a wrong wheelbase is what breaks the steer_delay_s compensation in the Gym (13 Dec).
        get0 = pp.vp.get

        def get(cfg, key, *a, **k):
            return wheelbase if key == 'vehicle.wheelbase_m' else get0(cfg, key, *a, **k)
        pp.vp.get = get
        print('SIMULATION ONLY: PP wheelbase -> %.3f m' % wheelbase, flush=True)
    if speed_csv is not None:
        # Race-car speeds (formula_line.py, friction ellipse): PP follows the planned_speed_mps of the line's speed
        # file instead of its own rule. Same points as the line CSV (both written by run_all.export), so the profile
        # is taken by index; still capped at v_max_mps and at the ceiling. Sim only, like everything in this file.
        import numpy as np
        sp = np.genfromtxt(speed_csv, delimiter=',', names=True)['planned_speed_mps']
        prof0 = pp.speed_profile

        def speed_profile(path, v_max, a_lat, a_accel, a_brake):
            v, info = prof0(path, v_max, a_lat, a_accel, a_brake)
            if len(sp) != path['n']:
                raise SystemExit('speed file has %d points, line %d: use the _speed.csv written with this line'
                                 % (len(sp), path['n']))
            v = np.minimum(sp, v_max)
            vv = 0.5 * (v + np.roll(v, -1))
            info = dict(info, lap_time_s=round(float(np.sum(path['seg'] / np.maximum(vv, 1e-3))), 2),
                        v_min=round(float(v.min()), 3), v_max=round(float(v.max()), 3), speed_file=str(speed_csv))
            return v, info
        pp.speed_profile = speed_profile
        print('SIMULATION ONLY: PP speeds from %s (%d points, %.2f-%.2f m/s)' % (speed_csv, len(sp), sp.min(),
                                                                                 sp.max()), flush=True)
    sys.argv = [pp.__file__] + rest
    return pp.main()


if __name__ == '__main__':
    sys.exit(main())
