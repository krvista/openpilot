"""Closed-loop sensitivity only. A gain count is not a measured steering response."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from tools.i6nv3_bench.phase240_timing import METRICS, S_METRICS, simulate
from tools.i6nv3_bench.phase247_replay import write_results
from tools.i6nv3_bench.phase251_bends import cases
from tools.i6nv3_bench.phase273_relief import HIGH, cut_counts


class Response:
  """Post-quantization actuator sensitivity. Neither the command nor nominal slew state is rewritten."""
  def __init__(self, mode, kph, response):
    if mode not in HIGH or not 0. <= response <= 1.:
      raise ValueError('invalid gain study')
    self.mode, self.kph, self.response = mode, kph, response
    self.used = 0
    self.peak, self.hold = 0., 0

  def __call__(self, req, wheel, parts):
    add, firm, rain = parts
    # Mirror the nominal Phase 107 hold and decay, including on frames with no trim.
    if abs(add) >= self.peak:
      self.peak, self.hold = abs(add), 200
    elif self.hold:
      self.hold -= 1
    else:
      self.peak = max(abs(add), self.peak-.01)
    # RoadSim angles have the opposite sign to CCNC steering angles. Assume aligned sensors and unit nominal gain.
    count = 0 if rain else cut_counts(self.mode, self.kph, -wheel, -wheel, -req, 1., 0., 0., 0., add, firm, self.peak)
    self.used += int(count > 0)
    return req - self.response * (count*.004) * (req-wheel)


def run(job):
  case, lag, modes, effects = job
  names = S_METRICS if case[-1] == 's_curve' else METRICS
  ref = simulate(case, [(False, {})], lag)[len(case):]
  rows = []
  for mode in modes:
    for effect in effects:
      response = Response(mode, case[0], effect)
      trial = simulate(case, [(False, {})], lag, wire_effect=response)[len(case):]
      row = dict(zip(('kph', 'side', 'model', 'ramp', 'seed', 'lat', 'scene'), case, strict=True))
      row.update(mode=mode, response=effect, lag=lag, used=response.used)
      for prefix, data in (('base_', ref), ('trial_', trial)):
        row.update(zip((prefix+m for m in names), data, strict=True))
      rows.append(row)
  return rows


if __name__ == '__main__':
  p = argparse.ArgumentParser(description=__doc__)
  p.add_argument('prefix')
  p.add_argument('--modes', nargs='+', choices=HIGH, default=HIGH)
  p.add_argument('--response', nargs='+', type=float, default=[1.])
  p.add_argument('--workers', type=int, default=2)
  args = p.parse_args()
  with ProcessPoolExecutor(args.workers) as pool:
    for holdout in (False, True):
      for s, suffix in ((True, 's'), (False, 'curve')):
        jobs = ((c, lag, args.modes, args.response) for c, lag, _ in cases(60, s, holdout))
        rows = [r for batch in pool.map(run, jobs) for r in batch]
        write_results(Path(args.prefix + ('-v' if holdout else '') + '-' + suffix + '.csv'), rows)
