"""Lower-controller isolation using identical model inputs, wheel signals, and post-event commands."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from copy import copy, deepcopy
from itertools import product
from pathlib import Path
from unittest.mock import patch

import numpy as np

from tools.i6nv3_bench import replay_cc as rc
from tools.i6nv3_bench.phase247_replay import write_results
from tools.i6nv3_bench.phase253_stress import injection
from tools.i6nv3_bench.phase295_curves import SPEEDS, trace
from tools.i6nv3_bench.phase296_preview import method_for

HORIZON = 50
EVENTS = tuple(product(('immediate', 'sustained'), ('positive', 'negative', 'left', 'right')))


def commands(case, lag, mode):
  """Feed one reference trajectory to both preview functions. Neither trial can observe future samples."""
  _, cd, _ = rc.load_e184().mk_controls()
  original = cd.Controls._anticipate
  preview = method_for(cd, mode, [0])
  other = None
  observations = []

  def observe(state, mf, cs, action, usable):
    nonlocal other
    if other is None:
      other = copy(state)
    lead = original(state, mf, cs, action, usable)
    trial = preview(other, mf, cs, action, usable)
    factor = float(np.degrees(state.VM.get_steer_from_curvature(-1., cs.vEgo, 0.)))
    observations.append((factor, (trial-lead)*factor, state._ant_add_deg, other._ant_add_deg, state._ant_firm, other._ant_firm))
    return lead

  with patch.object(cd.Controls, '_anticipate', observe):
    x, _ = trace(case, lag)
  factor, delta, add, trial_add, firm, trial_firm = np.array(observations).T
  if (not np.isfinite(observations).all() or not np.array_equal(firm, trial_firm)
      or not np.allclose(trial_add-add, delta, atol=1e-8, rtol=0)):
    raise ValueError('unexpected change to preview or firmness')
  # Use the same reference history even when the candidate would steer the car differently.
  # A local offset to the upstream request isolates the lower controller; this is not a second vehicle model.
  base = x['k_cmd'] * factor
  wheel = np.round(-np.stack([x['sas'], x['wheel']]), 1)
  wheel = np.column_stack((wheel[:, 0], wheel[:, :-1]))
  return x['v'], wheel, base, add, firm, delta


def inputs(signals, k, changed=False):
  speed, wheel, cmd, add, firm, delta = signals
  offset = delta[k] if changed else 0.
  return {'v': speed[k], 'cmd': cmd[k]+offset, 'wheel': wheel[0, k], 'mdps_angle_2': wheel[1, k], 'can_valid': True,
              'lane_prob_min': .95, 'cruise_enabled': True, 'corner_ahead': firm[k], 'corner_ahead_add_deg': add[k]+offset}


def snapshot(car):
  # Share only read-only descriptions. Rolling counters, histories and queued messages stay private.
  fixed = (car.structs, car.cc.CP, car.cc.CP_SP, car.cc.packer.dbc)
  return deepcopy(car, {id(x): x for x in fixed})


def read(car):
  active, angle, gain = rc.lkas_alt(car.msgs)
  if not np.isfinite((angle, gain)).all():
    raise ValueError('missing LKAS_ALT output')
  return angle, gain, int(active)


def assess(a, b, wheel):
  if a.shape != (HORIZON+1, 3) or b.shape != a.shape or wheel.shape != (2, HORIZON+1):
    raise ValueError('incomplete trial')
  if not all(np.isfinite(x).all() for x in (a, b, wheel)):
    raise ValueError('invalid output')
  different = (abs(b-a) > 1e-6).any(axis=1)
  if not different[0] or not a[0, 2]:
    raise ValueError('no change immediately before intervention')
  def effort(z):
    return (z[:, 0]-wheel)*z[:, 1]*z[:, 2]
  fa, fb = effort(a), effort(b)
  step = abs(b[1]-b[0])-abs(a[1]-a[0])
  jump = abs(fb[:, 1]-fb[:, 0])-abs(fa[:, 1]-fa[:, 0])
  first_equal = abs(a[1]-b[0])-abs(a[1]-a[0])
  return {'first': int(different[1]), 'changed': int(different[1:].sum()),
          'last': int(np.flatnonzero(different)[-1]),
          'effort_up': int((abs(fb[:, 1:]) > abs(fa[:, 1:])+1e-6).any(axis=0).sum()),
          'gain_up': int((b[1:, 1] > a[1:, 1]+1e-6).sum()), 'active_up': int((b[1:, 2] > a[1:, 2]).sum()),
          'angle_jump': int(step[0] > 1e-6), 'gain_jump': int(step[1] > 1e-6), 'effort_jump': int(max(jump) > 1e-6),
          'jump_if_equal': int(first_equal[0] > 1e-6 or first_equal[1] > 1e-6)}


def branch(pair, signals, i, pattern, event):
  cars = [snapshot(c) for c in pair]
  rows = [[read(c)] for c in cars]
  for j in range(HORIZON):
    # Both receive the reference request immediately, including CC-only lane-change inputs.
    kw = inputs(signals, i+j)
    kw.update(injection(event, j, pattern))
    for car, row in zip(cars, rows, strict=True):
      car.step(**kw)
      row.append(read(car))
  a, b = (np.array(x) for x in rows)
  return assess(a, b, signals[1][:, i-1:i+HORIZON])


def run(job):
  case, lag, mode = job
  signals = commands(case, lag, mode)
  env = rc.load_e184()
  pair = env.Car(), env.Car()
  common = {'kph': case[0], 'side': case[1], 'model': case[2], 'ramp': case[3], 'scene': case[-1], 'mode': mode}
  # Cover the first actual wire difference and the one with largest change in effective pull.
  first = strongest = None
  total = 0
  for k in range(len(signals[0])-HORIZON):
    for j, car in enumerate(pair):
      car.step(**inputs(signals, k, changed=bool(j)))
    a, b = (read(c) for c in pair)
    if not a[2] or a == b:
      continue
    total += 1
    wheel = signals[1][:, k]
    distance = np.max(abs((b[0]-wheel)*b[1]*b[2] - (a[0]-wheel)*a[1]*a[2]))
    if strongest is None or distance > strongest[0]:
      strongest = distance, k+1, tuple(snapshot(c) for c in pair)
      if first is None:
        first = strongest
  rows = []
  if first is not None:
    for i, fork in {point[1]: point[2] for point in (first, strongest)}.items():
      for pattern, event in EVENTS:
        rows.append({**common, 'index': i, 'pattern': pattern, 'event': event, **branch(fork, signals, i, pattern, event)})
  return {**common, 'preview_ticks': int((abs(signals[-1]) > 1e-7).sum()), 'wire_ticks': total, 'events': len(rows)}, rows


def cases():
  for v, side, model, bends in product(SPEEDS, (-1, 1), ('nominal', 'lagged'), (False, True)):
    yield (v, side, model, 1.6 if not bends else 2.6, 8 if model == 'nominal' else 9, 1.3, 's_curve' if bends else 'clear'), .055


if __name__ == '__main__':
  p = argparse.ArgumentParser(description=__doc__)
  p.add_argument('prefix')
  p.add_argument('--modes', nargs='+', default=['follow'])
  p.add_argument('--workers', type=int, default=2)
  args = p.parse_args()
  with ProcessPoolExecutor(args.workers) as pool:
    jobs = ((case, lag, m) for case, lag in cases() for m in args.modes)
    data = list(pool.map(run, jobs))
  write_results(Path(args.prefix+'-sites.csv'), [r for r, _ in data])
  write_results(Path(args.prefix+'-events.csv'), [r for _, batch in data for r in batch])
