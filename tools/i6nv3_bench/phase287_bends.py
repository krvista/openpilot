"""Run matched timing experiments. The road and simulator lag are only used for scoring and simulation."""
import argparse
import csv
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from unittest.mock import patch

import numpy as np

from tools.i6nv3_bench.phase240_timing import METRICS, S_METRICS, replay_cc, rs, simulate
from tools.i6nv3_bench.phase247_replay import write_results
from tools.i6nv3_bench.phase251_bends import cases
from tools.i6nv3_bench.phase287_adapt import MODES, Calibration, adaptive, fit


def run(job):
  case, lag, modes, calibration = job
  _, cd, _ = replay_cc.load_e184().mk_controls()
  bends = case[-1] == 's_curve'
  names = S_METRICS if bends else METRICS
  simulate_road = rs.simulate
  signed = []

  def measure(*args, **kwargs):
    trace = simulate_road(*args, **kwargs)
    if bends:
      # Same sustained crossing as phase240_timing.s_metrics, retaining the direction of the error.
      mid = int(round((8.+2*case[3])*100))
      t = trace['k_car'][mid-150:mid+200]*case[1] <= 0
      signed.append((np.flatnonzero(np.convolve(t, np.ones(10), mode='valid') == 10)[0]-150)*10)
    return trace

  rows = []
  with patch.object(rs, 'simulate', measure):
    ref = simulate(case, [(False, {})], lag)[len(case):]
    for mode in modes:
      count = [0]
      with patch.object(cd.Controls, '_anticipate', adaptive(cd, mode, calibration, count)):
        trial = simulate(case, [(False, {})], lag)[len(case):]
      row = dict(zip(('kph', 'side', 'model', 'ramp', 'seed', 'lat', 'scene'), case, strict=True))
      row.update(mode=mode, lag=lag, used=count[0], delay=calibration.seconds(case[0]))
      for prefix, values in (('base_', ref), ('trial_', trial)):
        row.update(zip((prefix+m for m in names), values, strict=True))
      if bends:
        row.update(base_signed_ms=signed[0], trial_signed_ms=signed[-1])
      rows.append(row)
  return rows


def main():
  p = argparse.ArgumentParser(description=__doc__)
  p.add_argument('prefix')
  p.add_argument('calibration', type=Path)
  p.add_argument('--modes', nargs='+', choices=MODES, default=MODES)
  p.add_argument('--workers', type=int, default=3)
  p.add_argument('--holdout', action='store_true')
  p.add_argument('--fixed', action='store_true', help='control experiment with a uniform 200 ms timing value')
  args = p.parse_args()
  with args.calibration.open(newline='') as handle:
    calibration = fit(csv.DictReader(handle))
  if args.fixed:
    calibration = Calibration(.200, .200)
  for bends, suffix in ((True, 's'), (False, 'curve')):
    jobs = ((case, lag, args.modes, calibration) for case, lag, _ in cases(60, bends, args.holdout))
    with ProcessPoolExecutor(args.workers) as pool:
      rows = [r for batch in pool.map(run, jobs) for r in batch]
    write_results(Path(f'{args.prefix}-{suffix}.csv'), rows)


if __name__ == '__main__':
  main()
