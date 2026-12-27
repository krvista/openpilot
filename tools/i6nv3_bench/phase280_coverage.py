"""Reproduce gain challenge selection and check low-speed return exposure against an archived reference."""
import argparse
from pathlib import Path

import numpy as np

from tools.i6nv3_bench.phase247_replay import chain, experiment, samples, write_results
from tools.i6nv3_bench.phase266_equivalence import validate_source
from tools.i6nv3_bench.phase273_relief import REPLAY
from tools.i6nv3_bench.phase275_unwind import CONFIRMED, unwind_trial


def coverage(name, mode, wheel, ref, trial):
  idx = ref['idx']
  if not np.array_equal(idx, trial['idx']) or not np.all(np.diff(idx) == 1) or len(idx) < 2:
    raise ValueError('mismatched reference')
  if idx[0] < 0 or idx[-1] >= len(wheel) or not np.isfinite(wheel[idx]).all():
    raise ValueError('missing wheel input')
  if not all(np.isfinite(t[k]).all() and t[k].shape == idx.shape for k in ('gain', 'bus', 'bus_on') for t in (ref, trial)):
    raise ValueError('invalid replay data')
  angle = abs(trial['bus']-ref['bus']) > .05
  gain = abs(trial['gain']-ref['gain']) > 1e-6
  active = trial['bus_on'] != ref['bus_on']
  if mode in REPLAY and (angle.any() or active.any() or (trial['gain'] > ref['gain']+1e-6).any()):
    raise ValueError('unexpected output in gain-only trial')
  different = angle | gain | active
  sites = np.flatnonzero(different & (idx > 320) & (idx+51 < idx[-1]) & ref['bus_on'].astype(bool))
  challenge = None
  if len(sites):
    j = sites[np.argmax(abs(ref['bus'][sites]-wheel[idx[sites]]))]
    challenge = f'{name}:{idx[j]+1}'
  return {'segment': name, 'mode': mode, 'samples': len(idx), 'active': int(ref['bus_on'].sum()), 'changed': int(different.sum()),
              'eligible': len(sites), 'challenge': challenge}


def replay(path, logs, reference, modes):
  models = samples(str(logs / (path.stem+'.zst')))
  chain.rc.load_e184()
  with np.load(path) as d, np.load(reference / path.name) as saved:
    start, end = validate_source(d, models[0])
    ref = {k: saved[k] for k in ('idx', 'gain', 'bus_on', 'bus')}
    if not np.array_equal(ref['idx'], np.arange(start, end)):
      raise ValueError('incomplete reference')
    for mode in modes:
      with unwind_trial(mode) if mode in CONFIRMED else experiment(mode, chain):
        trial = chain.run(str(path), win=f'{start}:{end}', models=models, replay_can_valid=True)
      yield coverage(path.stem, mode, d['ang'], ref, trial)


if __name__ == '__main__':
  p = argparse.ArgumentParser(description=__doc__)
  p.add_argument('output', type=Path)
  p.add_argument('reference', type=Path)
  p.add_argument('logs', type=Path)
  p.add_argument('archives', nargs='+', type=Path)
  p.add_argument('--modes', nargs='+', choices=(*REPLAY, *CONFIRMED), required=True)
  args = p.parse_args()
  if len({a.stem for a in args.archives}) != len(args.archives) or len(set(args.modes)) != len(args.modes):
    p.error('duplicate input or mode')
  write_results(args.output, [r for a in args.archives for r in replay(a, args.logs, args.reference, args.modes)])
