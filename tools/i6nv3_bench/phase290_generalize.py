"""High-speed timing at new ramps, loads, delays and noise seeds, with per-speed reporting."""
import argparse
import csv
from concurrent.futures import ProcessPoolExecutor
from itertools import product
from pathlib import Path

import numpy as np

from tools.i6nv3_bench.phase247_replay import write_results
from tools.i6nv3_bench.phase251_review import review
from tools.i6nv3_bench.phase287_adapt import fit
from tools.i6nv3_bench.phase287_bends import run

TRIALS = ('retime', 'limited', 'onset')


def scenarios(bends):
  for v, side, ramp, load, model in product(range(80, 111, 5), (-1, 1), (1.2, 3.4), (.85, 1.7), ('nominal', 'lagged')):
    seed, lag = (12, .045) if model == 'nominal' else (13, .09)
    yield (v, side, model, ramp, seed, load, 's_curve' if bends else 'clear'), lag


def summarize(rows, bends):
  if not len(rows):
    raise ValueError('no comparisons')
  if not np.isfinite(rows['used']).all() or (rows['used'] < 0).any() or np.any((rows['scene'] == 's_curve') != bends):
    raise ValueError('invalid exposure or scene')
  expected = None
  for mode in np.unique(rows['mode']):
    data = rows[rows['mode'] == mode]
    keys = ('kph', 'side', 'model', 'ramp', 'seed', 'lat', 'scene', 'lag')
    cases = set(zip(*(data[k] for k in keys), strict=True))
    if len(cases) != len(data):
      raise ValueError('repeated simulation case')
    if expected is not None and cases != expected:
      raise ValueError('unmatched simulation cases')
    expected = cases
    results = []
    for speed in (0, *np.unique(data['kph'])):
      batch = data[data['kph'] == speed] if speed else data
      result = review(batch, bends)
      used = int((batch['used'] > 0).sum())
      results.append({'mode': mode, 'kph': speed, 'exposed': used, 'ticks': int(batch['used'].sum()),
                      'status': 'unexposed' if not used else 'pass' if result['paired_ok'] else 'hold', **result})
    # The pooled mean must never hide a failed speed group.
    if any(r['status'] == 'hold' for r in results[1:]):
      results[0]['status'] = 'hold'
    yield from results


def main():
  p = argparse.ArgumentParser(description=__doc__)
  p.add_argument('prefix')
  p.add_argument('--calibration', type=Path, help='run new cases first, otherwise summarize an existing pair of CSV files')
  p.add_argument('--workers', type=int, default=2)
  args = p.parse_args()
  for bends, suffix in ((True, 's'), (False, 'curve')):
    target = Path(f'{args.prefix}-{suffix}.csv')
    if args.calibration:
      with args.calibration.open(newline='') as f:
        calibration = fit(csv.DictReader(f))
      jobs = ((case, lag, TRIALS, calibration) for case, lag in scenarios(bends))
      with ProcessPoolExecutor(args.workers) as pool:
        write_results(target, [r for batch in pool.map(run, jobs) for r in batch])
    data = np.genfromtxt(target, delimiter=',', names=True, encoding='utf-8', dtype=None, ndmin=1)
    write_results(Path(f'{args.prefix}-{suffix}-review.csv'), list(summarize(data, bends)))


if __name__ == '__main__':
  main()
