"""Offline preview timing through the existing 125–130 km/h fade. No learned extrapolation."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass
from itertools import product
from pathlib import Path

import numpy as np

from tools.i6nv3_bench.phase247_replay import write_results
from tools.i6nv3_bench.phase267_entry import smooth
from tools.i6nv3_bench.phase287_bends import run
from tools.i6nv3_bench.phase290_generalize import TRIALS, summarize

SPEEDS = (105, 110, 115, 120, 125, 126, 128, 129, 130, 131)


@dataclass(frozen=True)
class CruisePreview:
  """Filter time in seconds. Distance variant caps travel at 110 km/h × 200 ms above the transition."""
  distance: bool = False
  rearm_ticks: int = 0

  @staticmethod
  def speed_weight(speed):
    if not 75. < speed < 130.:
      return 0.
    return smooth(min((speed-75.)/5., (130.-speed)/5.))

  def seconds(self, speed):
    if not 75. < speed < 130.:
      return None
    if not self.distance:
      return .2
    # Smooth maximum of 110 and the actual speed, matching both slopes at 105 and 115.
    equivalent = 110. if speed <= 105. else speed if speed >= 115. else 110. + (speed-105.)**2/20.
    return .2 * 110. / equivalent


def scenarios(bends, separate=False):
  # The second set uses the separate 105 km/h road that failed in Phase 289.
  ramps = (1.6, 2.6) if separate else (1.2, 3.4)
  loads = (1.3,) if separate else (.85, 1.7)
  for v, side, ramp, load, model in product(SPEEDS, (-1, 1), ramps, loads, ('nominal', 'lagged')):
    if separate:
      variants = ((8, .055), (9, .055))
    else:
      variants = ((12, .045),) if model == 'nominal' else ((13, .09),)
    for seed, lag in variants:
      yield (v, side, model, ramp, seed, load, 's_curve' if bends else 'clear'), lag


def check_boundaries(rows):
  for row in rows:
    if row['kph'] >= 130 and row['used']:
      raise ValueError('correction outside the existing envelope')
    if not row['used'] and any(value != row['trial_'+k[5:]] for k, value in row.items() if k.startswith('base_')):
      raise ValueError('unexposed trajectory changed')


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('prefix')
  parser.add_argument('--workers', type=int, default=3)
  parser.add_argument('--separate', action='store_true')
  parser.add_argument('--distance', action='store_true')
  args = parser.parse_args()
  profile = CruisePreview(args.distance)
  with ProcessPoolExecutor(args.workers) as pool:
    for bends, suffix in ((True, 's'), (False, 'curve')):
      jobs = ((case, lag, TRIALS, profile) for case, lag in scenarios(bends, args.separate))
      rows = [r for batch in pool.map(run, jobs) for r in batch]
      check_boundaries(rows)
      for row in rows:
        row['profile'] = 'distance' if args.distance else 'time'
        row['speed_weight'] = profile.speed_weight(row['kph'])
      target = Path(f'{args.prefix}-{suffix}.csv')
      write_results(target, rows)
      data = np.genfromtxt(target, delimiter=',', names=True, encoding='utf-8', dtype=None, ndmin=1)
      results = list(summarize(data, bends))
      for result in results:
        result['profile'] = rows[0]['profile']
        if result['status'] == 'unexposed' and result['kph'] < 130:
          raise ValueError('no correction inside requested test range')
      write_results(Path(f'{args.prefix}-{suffix}-review.csv'), results)
      print(target, len(rows), flush=True)


if __name__ == '__main__':
  main()
