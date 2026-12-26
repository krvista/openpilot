"""Matched geometry and noise for the production baseline and isolated blend trial. Offline only."""
import argparse
import csv
from concurrent.futures import ProcessPoolExecutor
from itertools import product
from unittest.mock import patch

from tools.i6nv3_bench.phase240_timing import METRICS, S_METRICS, replay_cc, simulate
from tools.i6nv3_bench.phase251_blend import isolated


def run(item):
  case, lag, minimum, taper, *extra = item
  _, cd, _ = replay_cc.load_e184().mk_controls()
  result = simulate(case, [(False, {})], lag)
  method = isolated(cd, minimum, contact=taper, taper=taper)
  if extra and extra[0]:
    from tools.i6nv3_bench.phase267_entry import trim
    method = trim(cd, extra[0])
  with patch.object(cd.Controls, '_anticipate', method):
    other = simulate(case, [(False, {})], lag)
  return [*case, lag, *result[len(case):], *other[len(case):]]


def cases(minimum, bends, holdout=False):
  if holdout:
    for speed, side, model, ramp, seed in product((70, 85, 95, 105, 115), (-1, 1), ('nominal', 'lagged'), (1.6, 2.6), (8, 9)):
      yield (speed, side, model, ramp, seed, 1.3, 's_curve' if bends else 'clear'), .055, minimum
    return
  if bends:
    for speed, side, model, ramp, seed, lag in product((80, 90, 100, 110), (-1, 1), ('nominal', 'lagged'),
                                                       (1.8, 2.8), (4, 5), (.035, .075)):
      yield (speed, side, model, ramp, seed, 1.4, 's_curve'), lag, minimum
  else:
    for speed, side, ramp, seed, scene in product((45, 65, 82, 96, 108), (-1, 1), (1.4, 2.4), (6, 7),
                                                  ('clear', 'weak', 'taper', 'rain_gate')):
      yield (speed, side, 'nominal' if seed == 6 else 'lagged', ramp, seed, 1.25, scene), .035 if seed == 6 else .075, minimum


if __name__ == '__main__':
  p = argparse.ArgumentParser(description=__doc__)
  p.add_argument('prefix')
  p.add_argument('--minimum', type=int, choices=(60, 80), default=60)
  p.add_argument('--taper', action='store_true')
  p.add_argument('--holdout', action='store_true')
  p.add_argument('--trim', choices=('entry', 'upslope'))
  p.add_argument('--workers', type=int, default=3)
  args = p.parse_args()
  if args.trim and (args.minimum != 60 or args.taper):
    p.error('--trim has its own speed and contact gates')
  with ProcessPoolExecutor(args.workers) as pool:
    for bends, suffix, metrics in [(True, 's', S_METRICS), (False, 'curve', METRICS)]:
      with open(f'{args.prefix}-{suffix}.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['kph', 'side', 'model', 'ramp', 'seed', 'lat', 'scene', 'lag',
                    *(prefix + m for prefix in ('base_', 'trial_') for m in metrics)])
        w.writerows(pool.map(run, ((*case, args.taper, args.trim) for case in cases(args.minimum, bends, args.holdout))))
