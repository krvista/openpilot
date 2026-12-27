"""Upstream comparison only. Use phase307_wire.py for final steering and Phase 182."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from itertools import product
from pathlib import Path
from unittest.mock import patch

import numpy as np

from tools.i6nv3_bench.phase240_timing import METRICS, S_METRICS, crossing, metrics, replay_cc, rs, simulate
from tools.i6nv3_bench.phase247_replay import write_results
from tools.i6nv3_bench.phase287_adapt import adaptive
from tools.i6nv3_bench.phase290_generalize import summarize
from tools.i6nv3_bench.phase292_cruise import CruisePreview, scenarios

SPEEDS = (126, 127, 128, 129)
ROADS = ('standard', 'separate', 'fresh')
KEYS = ('kph', 'side', 'model', 'ramp', 'seed', 'lat', 'scene')


def cases(road, bends, speeds=SPEEDS):
  if road in ROADS[:2]:
    for case, lag in scenarios(bends, road == 'separate'):
      if case[0] == 126:
        for speed in speeds:
          yield (speed, *case[1:]), lag
  elif road == 'fresh':
    for v, side, ramp, load, model, seed in product(speeds, (-1, 1), (1.45, 2.25, 3.15), (.95, 1.6),
                                                    ('nominal', 'lagged'), (19, 20)):
      yield (v, side, model, ramp, seed, load, 's_curve' if bends else 'clear'), .04 if seed == 19 else .085
  else:
    raise ValueError(road)


def trace(case, lag, *, profile=None):
  """Capture the same RoadSim trajectory that supplied the original metrics."""
  x, row = simulate(case, [(False, {})], lag, speed_profile=profile, with_trace=True)
  values = row[len(case):]
  if not np.isfinite(values).all() or not all(np.isfinite(x[k]).all() for k in ('req', 'k_car', 'wheel', 'k_cmd')):
    raise ValueError('invalid simulation')
  return x, values


def score(case, trajectory, reference):
  x, values = trajectory
  v, side, _, ramp, _, load, scene = case
  peak = side * min(.004, load/(v/3.6)**2)
  if scene == 's_curve':
    result = dict(zip(S_METRICS, values, strict=True))
    result['signed_entry_ms'] = crossing(x['k_car']/peak, .5, ramp)
    index = int(round((8.+2*ramp)*100))
    above = x['k_car'][index-150:index+200]*side <= 0.
    idx = np.flatnonzero(np.convolve(above, np.ones(10), mode='valid') == 10)
    if not idx.size:
      raise ValueError('no sustained reversal')
    result['signed_reverse_ms'] = int(idx[0]-150)*10
    if abs(result['signed_entry_ms']) != result['entry_ms'] or abs(result['signed_reverse_ms']) != result['reverse_ms']:
      raise ValueError('inconsistent crossing')
  else:
    # Both trajectories now cross the same threshold, defined by the reference endpoints.
    wheel = reference['wheel']
    ref = wheel[300:350].mean(), wheel[900:1000].mean()
    result = dict(zip(METRICS, metrics(x, peak, ramp, ref), strict=True))
    result['abs_fixed_ms'] = abs(result['fixed_wheel_ms'])
  return result


def method_for(cd, mode, count):
  from tools.i6nv3_bench.phase314_cue import MODES as CUES, method
  if mode in CUES:
    return method(cd, mode, count)
  if mode == 'legacy':
    return adaptive(cd, 'retime', CruisePreview(distance=True), count)
  if mode == 'rearm':
    return adaptive(cd, 'retime', CruisePreview(distance=True, rearm_ticks=50), count)
  from tools.i6nv3_bench.phase296_preview import method_for as candidate
  return candidate(cd, mode, count)


def simulate_mode(case, lag, mode, profile=None):
  _, cd, _ = replay_cc.load_e184().mk_controls()
  count = [0]
  method = method_for(cd, mode, count)
  with patch.object(cd.Controls, '_anticipate', method):
    trial = trace(case, lag, profile=profile)
  return trial, count[0]


@lru_cache(maxsize=1)
def vm_points():
  state, _, _ = replay_cc.load_e184().mk_controls(real_vm=True)
  speeds = tuple(range(125, 131))
  gain = tuple(float(np.degrees(state.VM.get_steer_from_curvature(.001, v/3.6, 0.))) for v in speeds)
  if not np.isfinite(gain).all() or min(gain) <= 0.:
    raise ValueError('invalid vehicle model')
  return speeds, gain


def sensitivity(job):
  """Vary only the plant wheel-to-curvature conversion, identically for both arms."""
  params = rs.params
  speeds, gain = vm_points()

  def extend(*args, **kwargs):
    p = params(*args, **kwargs)
    if p['DEG_PER_K_KPH'][-1] >= speeds[0]:
      raise ValueError('check plant calibration before extending the table')
    return {**p, 'DEG_PER_K_KPH': (*p['DEG_PER_K_KPH'], *speeds), 'DEG_PER_K': (*p['DEG_PER_K'], *gain)}

  with patch.object(rs, 'params', extend):
    return paired(job)


def paired(job):
  case, lag, modes, *rest = job
  profile = rest[0] if rest else None
  base = trace(case, lag, profile=profile)
  ref = base[0]
  info = score(case, base, ref)
  rows = []
  for mode in modes:
    trial, used = simulate_mode(case, lag, mode, profile)
    alt = score(case, trial, ref)
    changed = int(np.count_nonzero(abs(ref['req']-trial[0]['req']) > 1e-7))
    if not used and (info != alt or changed):
      raise ValueError('unexposed trajectory changed')
    row = dict(zip(KEYS, case, strict=True))
    row.update(mode=mode, lag=lag, used=used, changed=changed)
    row.update({'base_'+k: v for k, v in info.items()})
    row.update({'trial_'+k: v for k, v in alt.items()})
    rows.append(row)
  return rows


def evaluate(data, bends):
  results = list(summarize(data, bends))
  for row in results:
    batch = data[data['mode'] == row['mode']]
    if row['kph']:
      batch = batch[batch['kph'] == row['kph']]
    row['response_cases'] = int(np.count_nonzero(batch['changed']))
    if not bends:
      row['fixed_ms_delta'] = float(np.mean(batch['trial_abs_fixed_ms']-batch['base_abs_fixed_ms']))
    row['screen'] = row['status'] if row['response_cases'] else 'unexposed'
    if row['screen'] == 'pass' and not bends and not row['fixed_ms_delta'] < 0.:
      row['screen'] = 'hold'
  for row in results:
    if not row['kph'] and any(r['kph'] and r['mode'] == row['mode'] and r['screen'] != 'pass' for r in results):
      if row['screen'] == 'pass':
        row['screen'] = 'hold'
    yield row


def main():
  p = argparse.ArgumentParser(description=__doc__)
  p.add_argument('prefix')
  p.add_argument('--roads', nargs='+', choices=ROADS, default=ROADS[:2])
  p.add_argument('--modes', nargs='+', default=['legacy'])
  p.add_argument('--speeds', nargs='+', type=float, default=SPEEDS)
  p.add_argument('--workers', type=int, default=3)
  p.add_argument('--vm-sensitivity', action='store_true')
  args = p.parse_args()
  if any(len(set(values)) != len(values) for values in (args.speeds, args.roads, args.modes)):
    p.error('duplicate trial')
  if not np.isfinite(args.speeds).all() or min(args.speeds) <= 0:
    p.error('invalid speed')
  with ProcessPoolExecutor(args.workers) as pool:
    for road, bends in product(args.roads, (False, True)):
      jobs = ((c, lag, args.modes) for c, lag in cases(road, bends, args.speeds))
      rows = [row for batch in pool.map(sensitivity if args.vm_sensitivity else paired, jobs) for row in batch]
      name = f"{args.prefix}-{road}-{'s' if bends else 'curve'}"
      write_results(Path(name+'.csv'), rows)
      data = np.genfromtxt(name+'.csv', delimiter=',', names=True, encoding='utf-8', dtype=None, ndmin=1)
      write_results(Path(name+'-review.csv'), list(evaluate(data, bends)))
      print(name, len(rows), flush=True)


if __name__ == '__main__':
  main()
