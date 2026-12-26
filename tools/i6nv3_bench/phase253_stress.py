"""Synthetic interrupts inside recorded active turns. Inputs after injection are open-loop."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from contextlib import nullcontext
from pathlib import Path
from unittest.mock import patch

import numpy as np

from tools.i6nv3_bench.phase247_replay import chain, experiment, samples, write_results


def simulate(job):
  archive, logs, center, *extra = job
  models = samples(str(logs / (archive.stem + '.zst')))
  with np.load(archive) as d:
    if not np.allclose(models[0], d['model_t20'], atol=1e-6, rtol=0):
      raise ValueError('timestamps')
    start = max(center-300, d['T'].searchsorted(models[0][0]))
    stop = center+50
    if center-start < 100 or stop > len(d['T']):
      raise ValueError('insufficient context')
    wheel = np.stack([d['ang'], d['mdps_ang2_hold']])[:, start:stop]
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
      for mode in ('base', 'tapered'):
        with nullcontext() if mode == 'base' else experiment(mode, chain):
          if extra:
            from tools.i6nv3_bench.phase255_state import Trace
            traces.append(Trace())
          pair.append(chain.run(str(archive), win=f'{start}:{stop}', models=models, replay_can_valid=True, trace=traces[-1] if extra else None))
    a, b = pair
    i = center-start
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
  args = parser.parse_args()
  jobs = [(args.archives / (key+'.npz'), args.logs, int(index)) for key, index in (item.split(':') for item in args.turns)]
  if args.audit:
    jobs = [(*job, args.audit) for job in jobs]
  with ProcessPoolExecutor(2) as pool:
    write_results(args.output, [r for batch in pool.map(simulate, jobs) for r in batch])
