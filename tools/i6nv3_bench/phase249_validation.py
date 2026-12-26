"""Holdout bends, including low-confidence lanes, width changes and delayed wheel response."""
import csv
import sys
from concurrent.futures import ProcessPoolExecutor
from itertools import product

from tools.i6nv3_bench.phase240_timing import METRICS, simulate
from tools.i6nv3_bench.phase248_timing import PROFILES

CASES = {'base': {}, 'blend': PROFILES['blend'], 'smooth': PROFILES['smooth'],
         'mild': {'ANT_ENTRY_GAIN': .24, 'ANT_TAU_S': .13}}


def run(args):
  speed, side, ramp, seed, scene = args
  case = speed, side, 'nominal' if seed == 6 else 'lagged', ramp, seed, 1.25, scene
  lag = .035 if seed == 6 else .075
  row = simulate(case, [(False, p) for p in CASES.values()], lag)
  return [*args, *row[len(case):]]


if __name__ == '__main__':
  cases = product((45, 65, 82, 96, 108), (-1, 1), (1.4, 2.4), (6, 7), ('clear', 'weak', 'taper', 'rain_gate'))
  with open(sys.argv[1], 'w', newline='') as f, ProcessPoolExecutor(2) as pool:
    w = csv.writer(f)
    w.writerow(['kph', 'side', 'ramp', 'seed', 'scene', *(name + '_' + key for name in CASES for key in METRICS)])
    for result in pool.map(run, cases):
      w.writerow(result)
      f.flush()
