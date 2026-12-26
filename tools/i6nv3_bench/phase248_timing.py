"""Paired S-bend simulation. Additional actuator lag is a sensitivity test, not a model of human torque."""
import csv
import sys
from concurrent.futures import ProcessPoolExecutor
from itertools import product

from tools.i6nv3_bench.phase240_timing import S_METRICS, simulate

PROFILES = {
  'base': {},
  'blend': {'ANT_ENTRY_GAIN': .23, 'ANT_TAU_S': .135},
  'smooth': {'ANT_TAU_S': .15},
  'exit': {'ANT_UNWIND': True, 'ANT_EXIT_GAIN': .03, 'ANT_EXIT_CAP_DEG': .2},
}


def run(args):
  speed, side, ensemble, ramp, seed, lag = args
  case = speed, side, ensemble, ramp, seed, 1.4, 's_curve'
  row = simulate(case, [(False, p) for p in PROFILES.values()], lag)
  return [*args, *row[len(case):]]


if __name__ == '__main__':
  cases = product((80, 90, 100, 110), (-1, 1), ('nominal', 'lagged'), (1.8, 2.8), (4, 5), (.035, .075))
  with open(sys.argv[1], 'w', newline='') as f, ProcessPoolExecutor(2) as pool:
    writer = csv.writer(f)
    writer.writerow(['kph', 'side', 'ensemble', 'ramp', 'seed', 'wheel_lag',
                     *(name + '_' + key for name in PROFILES for key in S_METRICS)])
    for result in pool.map(run, cases):
      writer.writerow(result)
      f.flush()
