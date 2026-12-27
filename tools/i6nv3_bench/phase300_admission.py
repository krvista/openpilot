"""Offline one-cycle admission test. Advance copies only, never splice output or alter saved histories."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from tools.i6nv3_bench import replay_cc as rc
from tools.i6nv3_bench.phase247_replay import write_results
from tools.i6nv3_bench.phase253_stress import injection
from tools.i6nv3_bench.phase298_handoff import EVENTS, HORIZON, branch, cases, commands, inputs, read, snapshot


def can_return(a, b, future, wheel):
  """Given a possible reference next step, would a return create a larger jump?"""
  if not np.isfinite([a, b, future]).all() or not np.isfinite(wheel).all():
    raise ValueError('nonfinite projection')
  for i in range(2):
    if abs(future[i]-b[i]) > abs(future[i]-a[i])+1e-6:
      return False
  def torque_proxy(x):
    return (x[0]-wheel)*x[1]*x[2]
  return not np.any(abs(torque_proxy(future)-torque_proxy(b)) > abs(torque_proxy(future)-torque_proxy(a))+1e-6)


def projection(stock, proposed, current):
  """Hold the measured vehicle state and current request. No future model or driver input."""
  a, b = read(stock), read(proposed)
  wheel = np.array([current['wheel'], current['mdps_angle_2']])
  if not a[2] or a[2] != b[2] or b[1] > a[1]+1e-6:
    return 'authority'
  if np.any(abs(b[0]-wheel)*b[1] > abs(a[0]-wheel)*a[1]+1e-6):
    return 'effort'
  for pattern, event in (('sustained', 'control'), *EVENTS):
    kw = {**current, **injection(event, 0, pattern)}
    next_ref = snapshot(stock)
    next_ref.step(**kw)
    future = read(next_ref)
    if not can_return(a, b, future, wheel):
      return 'jump'
    test = snapshot(proposed)
    test.step(**kw)
    if read(test) != future:
      return 'memory'
  return 'admit'


def run(job):
  case, lag, mode = job
  signals = commands(case, lag, mode)
  env = rc.load_e184()
  base = env.Car()
  results = []
  counts = {'unchanged': 0, 'authority': 0, 'effort': 0, 'jump': 0, 'memory': 0, 'admit': 0}
  key = {'kph': case[0], 'side': case[1], 'model': case[2], 'ramp': case[3], 'scene': case[-1], 'mode': mode}
  for k in range(len(signals[0])-HORIZON):
    now = inputs(signals, k)
    if abs(signals[-1][k]) < 1e-7:
      base.step(**now)
      continue
    # This is a necessary-condition probe, not a chain of admitted corrections.
    proposed = snapshot(base)
    proposed.step(**inputs(signals, k, changed=True))
    base.step(**now)
    gate = 'unchanged' if read(base) == read(proposed) else projection(base, proposed, now)
    counts[gate] += 1
    if gate == 'admit':
      for pattern, event in EVENTS:
        result = branch((base, proposed), signals, k+1, pattern, event)
        results.append({**key, 'index': k+1, 'pattern': pattern, 'event': event, **result})
  return {**key, **counts}, results


if __name__ == '__main__':
  p = argparse.ArgumentParser(description=__doc__)
  p.add_argument('prefix')
  p.add_argument('--mode', default='follow')
  p.add_argument('--workers', type=int, default=2)
  args = p.parse_args()
  with ProcessPoolExecutor(args.workers) as pool:
    data = list(pool.map(run, ((c, lag, args.mode) for c, lag in cases())))
  totals = [r for r, _ in data]
  write_results(Path(args.prefix+'-admit.csv'), totals)
  if any(r['admit'] for r in totals):
    write_results(Path(args.prefix+'-events.csv'), [r for _, batch in data for r in batch])
  else:
    print('No exposed trials admitted. Intervention performance cannot be scored.')
