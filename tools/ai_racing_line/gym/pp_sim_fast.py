#!/usr/bin/env python3
"""SIMULATION ONLY: run the car's pure_pursuit_driver.py UNCHANGED, with its speed ceiling raised for the Gym.

The car file caps every speed parameter at SPEED_CEILING = 1.5 m/s (= the mux ceiling; the real limit on the car).
To test the GA line at 2-3 m/s in the Gym, this wrapper imports the car's module, raises that ONE constant in memory
and starts its node. The car file on disk is not touched, and this file must never run on the car.

  python3 pp_sim_fast.py --car-repo ~/f1tenth_uj_car --ceiling 3.5 --ros-args -p path_csv:=... -p v_max_mps:=3.0 ...
"""
import sys
from pathlib import Path


def main():
    argv = sys.argv[1:]
    car = Path('~/f1tenth_uj_car').expanduser()
    ceiling = 3.5
    rest = []
    i = 0
    while i < len(argv):
        if argv[i] == '--car-repo':
            car = Path(argv[i + 1]).expanduser()
            i += 2
        elif argv[i] == '--ceiling':
            ceiling = float(argv[i + 1])
            i += 2
        else:
            rest.append(argv[i])
            i += 1
    if ceiling > 5.0:
        raise SystemExit('ceiling %.1f m/s: refused (> 5 m/s)' % ceiling)
    sys.path.insert(0, str(car / 'tools/real_car_tests'))
    import pure_pursuit_driver as pp
    print('SIMULATION ONLY: pure_pursuit_driver from %s, SPEED_CEILING %.2f -> %.2f m/s'
          % (pp.__file__, pp.SPEED_CEILING, ceiling), flush=True)
    pp.SPEED_CEILING = ceiling
    sys.argv = [pp.__file__] + rest
    return pp.main()


if __name__ == '__main__':
    sys.exit(main())
