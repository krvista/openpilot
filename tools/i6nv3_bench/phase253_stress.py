"""Synthetic interrupts inside recorded active turns. Inputs after injection are open-loop."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from contextlib import nullcontext
from functools import partial
from pathlib import Path
from unittest.mock import patch

import numpy as np

from tools.i6nv3_bench.phase247_replay import chain, experiment, samples, write_results
from tools.i6nv3_bench.phase266_equivalence import validate_source


def transition(a, b, i):
  """Actual steps, separate from the hypothetical switch to the reference controller."""
  if not np.array_equal(a['idx'], b['idx']) or not 0 < i < len(a['idx']):
    raise ValueError('unpaired transition')
  def step(key):
    return abs(b[key][i]-b[key][i-1]) - abs(a[key][i]-a[key][i-1])
  return {'gain_up': int((b['gain'][i:] > a['gain'][i:] + 1e-6).sum()),
          'active_up': int((b['bus_on'][i:] & ~a['bus_on'][i:]).sum()),
          'step_delta_deg': round(float(step('bus')), 4), 'gain_step_delta': round(float(step('gain')), 6)}


def replay_window(start, wheel, center, from_start):
  if from_start:
    # A segment can start before the first second-sensor sample. Never fill or skip interior gaps.
    ready = np.flatnonzero(np.isfinite(wheel[:, start:]).all(axis=0))
    if not len(ready):
      raise ValueError('missing wheel pair')
    start += int(ready[0])
  else:
    start = max(start, center-300)
  stop = center+50
  if center-start < 100 or stop > wheel.shape[1]:
    raise ValueError('insufficient context')
  if not np.isfinite(wheel[:, start:stop]).all():
    raise ValueError('missing wheel data in replay window')
  return start, stop


def simulate(job, candidate='tapered', from_start=False):
  archive, logs, center, *extra = job
  models = samples(str(logs / (archive.stem + '.zst')))
  with np.load(archive) as d:
    first_model, _ = validate_source(d, models[0])
    wheel = np.stack([d['ang'], d['mdps_ang2_hold']])
    start, stop = replay_window(first_model, wheel, center, from_start)
    wheel = wheel[:, start:stop]
  original = chain.rc.Route.inputs
  rows = []
  for event in ('control', 'left', 'right', 'positive', 'negative'):
    def inputs(route, k, gear, event=event):
      kw, wm, hod = original(route, k, gear)
      if k >= center:
        if event in ('left', 'right'):
          kw['blinker'], kw['blinker_right'] = event == 'left', event == 'right'
        elif event != 'control':
          kw['tq'] = (1 if event == 'positive' else -1) * (180 if k < center+5 else 300)
          kw['pressed'] = k >= center+5
      return kw, wm, hod
    pair, traces = [], []
    with patch.object(chain.rc.Route, 'inputs', inputs):
      for mode in ('base', candidate):
        with nullcontext() if mode == 'base' else experiment(mode, chain):
          if extra:
            from tools.i6nv3_bench.phase255_state import Trace
            traces.append(Trace())
          pair.append(chain.run(str(archive), win=f'{start}:{stop}', models=models, replay_can_valid=True, trace=traces[-1] if extra else None))
    a, b = pair
    i = center-start
    if not np.array_equal(a['idx'], np.arange(start, stop)):
      raise ValueError('mismatched replay window')
    if not all(np.isfinite(x).all() for x in (wheel, a['bus'], b['bus'], a['gain'], b['gain'])):
      raise ValueError('nonfinite')
    delta = np.abs(b['bus']-a['bus'])
    changed = (delta > .05) | (abs(b['gain']-a['gain']) > 1e-6) | (b['bus_on'] != a['bus_on'])
    def proxy(x):
      return abs(x['bus']-wheel) * x['gain'] * x['bus_on']
    increased = ((proxy(b) - proxy(a)) > 1e-6).any(axis=0)
    # Counterfactual only: quantify the step incurred by switching to a parallel
    # stock trace on the first intervention frame. Do not splice any live packets.
    step = abs(a['bus'][i]-b['bus'][i-1])
    base_step = abs(a['bus'][i]-a['bus'][i-1])
    gain_step = abs(a['gain'][i]-b['gain'][i-1])
    base_gain_step = abs(a['gain'][i]-a['gain'][i-1])
    rows.append({'segment': archive.stem, 'index': center, 'event': event, 'pre_changed': changed[i-20:i].sum(),
                 'changed': changed[i:].sum(), 'first': int(changed[i]), 'up': increased[i:].sum(),
                 'max_angle_deg': round(float(delta[i:].max()), 3),
                 'base_step': round(float(base_step), 3), 'switch_step': round(float(step), 3),
                 'base_gain_step': round(float(base_gain_step), 3), 'switch_gain_step': round(float(gain_step), 3)})
    rows[-1].update(candidate=candidate, warmup=i, start=start, prior_changed=int(changed[i-1]), **transition(a, b, i))
    if extra:
      from tools.i6nv3_bench.phase255_state import audit
      rows[-1].update(audit(a, b, wheel, i, *traces, method=extra[0]))
  return rows


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('output', type=Path)
  parser.add_argument('logs', type=Path)
  parser.add_argument('archives', type=Path)
  parser.add_argument('turns', nargs='+', help='segment:index on carState grid')
  parser.add_argument('--audit', choices=('memory', 'peak', 'floor'))
  parser.add_argument('--from-start', action='store_true', help='start at the first available model and wheel pair')
  parser.add_argument('--candidate', choices=('tapered', 'entry', 'upslope'), default='tapered')
  parser.add_argument('--workers', type=int, default=2)
  args = parser.parse_args()
  jobs = [(args.archives / (key+'.npz'), args.logs, int(index)) for key, index in (item.split(':') for item in args.turns)]
  if args.audit:
    jobs = [(*job, args.audit) for job in jobs]
  with ProcessPoolExecutor(args.workers) as pool:
    write_results(args.output, [r for batch in pool.map(partial(simulate, candidate=args.candidate, from_start=args.from_start), jobs) for r in batch])
