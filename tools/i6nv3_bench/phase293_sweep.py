"""Cross speed boundaries during simulated curve entry and quantify rearming steps."""
import argparse
import math
from concurrent.futures import ProcessPoolExecutor
from itertools import product
from pathlib import Path
from unittest.mock import patch

import numpy as np

from tools.i6nv3_bench.phase240_timing import METRICS, replay_cc, simulate
from tools.i6nv3_bench.phase247_replay import write_results
from tools.i6nv3_bench.phase287_adapt import adaptive
from tools.i6nv3_bench.phase292_cruise import CruisePreview


def sweep(t, center, direction, crossing):
  """A smooth change of ±3 km/h, or small fluctuations with less than one second per half cycle."""
  if direction == 0:
    return center + .2*np.cos(2*np.pi*t/1.6)
  return center + direction*3.*np.tanh((t-crossing)/1.5)


def scenarios():
  for center, direction, side, model, ramp in product((115, 125, 130), (-1, 0, 1), (-1, 1), ('nominal', 'lagged'), (1.2, 2.6)):
    for crossing in ((3.05, 3.45, 4.4) if direction else (0.,)):
      yield center, direction, side, model, ramp, crossing


def run(job):
  center, direction, side, model, ramp, crossing = job
  case = (center, side, model, ramp, 14, 1.4, 'clear')
  _, cd, _ = replay_cc.load_e184().mk_controls()
  lag = .045 if model == 'nominal' else .090

  def profile(t):
    return sweep(t, center, direction, crossing)

  def drive():
    row = simulate(case, [(False, {})], lag, speed_profile=profile)
    return dict(zip(METRICS, row[len(case):], strict=True))

  base = drive()
  out = []
  for ticks in (0, 50):
    trace, count = [], [0]
    wrapped = adaptive(cd, 'retime', CruisePreview(distance=True, rearm_ticks=ticks), count)

    def observe(state, mf, cs, action, usable, wrapped=wrapped, trace=trace):
      value = wrapped(state, mf, cs, action, usable)
      # Compare with the unmodified preview filter on this very tick, at this trajectory.
      delta = value - state._ant_lp2
      deg = math.degrees(state.VM.get_steer_from_curvature(-delta, cs.vEgo, 0.))
      trace.append((3.6*cs.vEgo, deg, state._timing_clear))
      return value

    with patch.object(cd.Controls, '_anticipate', observe):
      test = drive()
    speed, angle, clear = np.array(trace).T
    if not np.allclose(speed, profile(np.arange(len(speed))*.01), atol=1e-8, rtol=0):
      raise ValueError('vehicle and preview speeds differ')
    if not np.isfinite(angle).all() or np.any(np.abs(angle) > .180001) or np.any(angle[(speed >= 130) | (clear < 100)]):
      raise ValueError('invalid preview correction')
    if not count[0] and base != test:
      raise ValueError('inactive comparison diverged')
    steps = np.abs(np.diff(angle, prepend=0.))
    first = (clear == 100) & (np.roll(clear, 1) == 99)
    out.append({'kph': center, 'direction': direction, 'side': side, 'model': model, 'ramp': ramp, 'crossing': crossing,
                'rearm_ticks': ticks, 'used': count[0], 'first_deg': float(steps[first].max(initial=0.)),
                'max_step_deg': float(steps.max()), 'max_deg': float(np.abs(angle).max()),
                **{p+k: v for p, vals in (('base_', base), ('trial_', test)) for k, v in vals.items()}})
  return out


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('output', type=Path)
  parser.add_argument('--workers', type=int, default=2)
  args = parser.parse_args()
  with ProcessPoolExecutor(args.workers) as pool:
    write_results(args.output, [row for group in pool.map(run, scenarios()) for row in group])
