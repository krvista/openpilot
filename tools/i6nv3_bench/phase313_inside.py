"""Score inward travel and centring separately on matched, decoded-message trajectories."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from itertools import product
from pathlib import Path

import numpy as np

from tools.i6nv3_bench.phase247_replay import write_results
from tools.i6nv3_bench.phase295_curves import KEYS, SPEEDS
from tools.i6nv3_bench.phase307_wire import drive, measure
from tools.i6nv3_bench.phase314_cue import MODES

TEST_SPEEDS = (80, 100, 115, *SPEEDS)


def roads():
  for v, side, model, bends in product(TEST_SPEEDS, (-1, 1), ('nominal', 'lagged'), (False, True)):
    yield (v, side, model, 2.6 if bends else 1.6, 8 if model == 'nominal' else 9, 1.3, 's_curve' if bends else 'clear'), .055


def inward(base, trial, side):
  """RoadSim e is positive right. Never penalise recovery from an outside offset up to centre."""
  if (side not in (-1, 1) or base.shape != trial.shape or base.ndim != 1 or not len(base)
      or not np.isfinite(base).all() or not np.isfinite(trial).all()):
    raise ValueError('invalid paired lateral errors')
  a = base*side*100.
  b = trial*side*100.
  # Positive parts at the SAME tick, before taking the maximum. Peak-to-peak alone misses earlier cutting.
  ia, ib = np.maximum(a, 0.), np.maximum(b, 0.)
  return {'base_inside_cm': ia.max(), 'trial_inside_cm': ib.max(),
          'added_inside_cm': max(0., float((ib-ia).max())),
          'new_inside_cm': float(ib[a <= 0.].max(initial=0.)),
          'inside_ticks': int(np.count_nonzero(ib-ia > 1e-6)),
          'base_rms_cm': np.sqrt(np.mean(a*a)), 'trial_rms_cm': np.sqrt(np.mean(b*b))}


def windows(case, size):
  _, side, _, ramp, _, _, scene = case
  if scene not in ('clear', 's_curve') or size < 1000:
    raise ValueError('unsupported geometry')
  yield 'before', side, slice(350, 500)
  if scene == 'clear':
    yield 'bend', side, slice(500, size)
  else:
    zero = round((8.+2*ramp)*100)
    if not 500 < zero < size:
      raise ValueError('incomplete S-curve')
    yield 'bend', side, slice(500, zero)
    yield 'reverse', -side, slice(zero, size)


def compare(job):
  case, lag, modes, response = job
  flat, _, _ = drive((*case[:5], 0., case[6]), lag, response=response)
  base, bus, _ = drive(case, lag, response=response)
  ref = measure(case, base, flat)
  out = []
  for mode in modes:
    x, sent, used = drive(case, lag, mode, response)
    other = measure(case, x, flat)
    if bus.shape != sent.shape or not np.array_equal(x['k_road'], base['k_road']) or not np.array_equal(x['t'], base['t']):
      raise ValueError('unpaired trajectory')
    changed = (abs(sent[:, 5:]-bus[:, 5:]) > 1e-6).any(axis=1)
    if (not used and changed.any()) or (not changed.any() and not np.array_equal(base['e'], x['e'])):
      raise ValueError('unexplained trajectory change')
    # A sustained wheel-angle difference is an observable signal, not a perception measurement.
    cue = (x['wheel'][350:500]-base['wheel'][350:500])*case[1]
    sustained = np.convolve((cue >= .05).astype(int), np.ones(10), mode='valid')
    row = dict(zip(KEYS, case, strict=True), mode=mode, response=response, lag=lag, used=used,
               changed=int(changed.sum()), before_changed=int(changed[350:500].sum()),
               signal=int((sustained == 10).any()), peak_signal_deg=cue.max(initial=0.),
               active_diff=int((bus[:, 7] != sent[:, 7]).sum()))
    for prefix, values in (('base_', ref), ('trial_', other)):
      row.update({prefix+k: v for k, v in values.items()})
    for window, side, region in windows(case, len(changed)):
      stats = inward(base['e'][region], x['e'][region], side)
      out.append({**row, 'window': window, 'start': region.start, 'stop': region.stop, **stats})
  return out


if __name__ == '__main__':
  p = argparse.ArgumentParser(description=__doc__)
  p.add_argument('output', type=Path)
  p.add_argument('--modes', nargs='+', choices=MODES, default=MODES)
  p.add_argument('--workers', type=int, default=3)
  p.add_argument('--response', type=float, default=0.)
  args = p.parse_args()
  if len(set(args.modes)) != len(args.modes):
    p.error('repeated mode')
  with ProcessPoolExecutor(args.workers) as pool:
    jobs = ((c, lag, args.modes, args.response) for c, lag in roads())
    write_results(args.output, [row for rows in pool.map(compare, jobs) for row in rows])
