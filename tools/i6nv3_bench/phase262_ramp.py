"""Inject re-intervention during compact gain recovery with the recorded upper request."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from contextlib import nullcontext
from pathlib import Path
from unittest.mock import patch

import numpy as np

from tools.i6nv3_bench.phase250_wire import chain, experiment, wire, write_results
from tools.i6nv3_bench.phase255_state import compare


def stress(job):
  path, i, event = job
  env = chain.rc.load_e184()
  route = chain.rc.Route(str(path), cmd='used', mdps='hold')
  feed = chain.rc.load_feed(route, 'auto')
  zero = chain.rc.mdps_zero_source(route, 'logged')
  if i < 1 or i+50 > route.n:
    raise ValueError('window')
  source = route.inputs

  def inputs(k, gear):
    kw, w, h = source(k, gear)
    if k >= i:
      if event in ('left', 'right'):
        kw['blinker'], kw['blinker_right'] = event == 'left', event == 'right'
      else:
        kw['tq'] = (1 if event == 'positive' else -1) * (180 if k < i+5 else 300)
        kw['pressed'] = k >= i+5
    return kw, w, h

  pair = []
  with patch.object(route, 'inputs', inputs), patch.object(route, 'n', i+50):
    for mode in ('base', 'compact'):
      with nullcontext() if mode == 'base' else experiment(mode, chain):
        pair.append(wire(route, env, feed, zero))
  a, b = pair
  wheel = np.stack([route.d[k][:i+50] for k in ('ang', 'mdps_ang2_hold')])
  if not np.isfinite(wheel[:, i-1:]).all():
    raise ValueError('missing sensor')
  changed, up = compare(a, np.stack([b[k] for k in ('bus_on', 'bus', 'gain')], axis=1), wheel)
  if not changed[i-1]:
    raise ValueError(f'{path.stem}:{i} no correction preceding injection')
  row = {'segment': path.stem, 'index': i, 'event': event, 'changed': changed[i:].sum(), 'up': up[i:].sum()}
  for name, x in zip(('base', 'compact'), pair, strict=True):
    gain = x['gain'] * x['bus_on']
    row[name+'_previous'] = round(gain[i-1], 4)
    row[name+'_first'] = round(gain[i], 4)
    row[name+'_step'] = round(abs(gain[i]-gain[i-1]), 4)
  return row


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('output', type=Path)
  parser.add_argument('archives', type=Path)
  parser.add_argument('points', nargs='+', help='segment:index')
  args = parser.parse_args()
  jobs = [(args.archives / (key+'.npz'), int(index), event) for key, index in (p.split(':') for p in args.points)
          for event in ('left', 'right', 'positive', 'negative')]
  with ProcessPoolExecutor(3) as pool:
    write_results(args.output, list(pool.map(stress, jobs)))
