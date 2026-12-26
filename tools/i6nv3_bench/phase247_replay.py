"""Run offline steering comparisons from the repo root, using matching single-segment v29 NPZs and rlogs."""
import argparse
import csv
from concurrent.futures import ProcessPoolExecutor
from contextlib import nullcontext
from pathlib import Path

import numpy as np

from tools.i6nv3_bench.phase228_check import chain, samples
from tools.i6nv3_bench.phase247_score import score
from tools.i6nv3_bench.phase247_trials import experiment


def compare(job):
  archive, logs, modes = job
  models = samples(str(logs / (archive.stem + '.zst')))
  chain.rc.load_e184()
  with np.load(archive) as data:
    t = data['T']
    start = t.searchsorted(models[0][0])
    if len(models[0]) < 2 or not np.allclose(models[0], data['model_t20'], atol=1e-6, rtol=0):
      raise ValueError(f'{archive}: model timestamps')
    if start >= len(t) or np.diff(models[0]).max() > .25 or t[-1]-models[0][-1] > .25:
      raise ValueError(f'{archive}: model coverage')
    if data['can_valid'].dtype != np.bool_ or len(data['can_valid']) != len(t):
      raise ValueError(f'{archive}: missing CAN validity')
    rows, windows = [], []
    for mode in ['base', *modes]:
      with nullcontext() if mode == 'base' else experiment(mode, chain):
        trial = chain.run(str(archive), win=f'{start}:{len(t)}', models=models, replay_can_valid=True)
      if mode == 'base':
        base = trial
      row, events = score(data, base, trial)
      rows.append(dict(segment=archive.stem, mode=mode, **row))
      windows.extend(dict(segment=archive.stem, mode=mode, **w) for w in events)
    return rows, windows


def write_results(path, results):
  with path.open('w', newline='') as f:
    if results:
      writer = csv.DictWriter(f, fieldnames=results[0])
      writer.writeheader()
      writer.writerows(results)


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('output', type=Path)
  parser.add_argument('logs', type=Path)
  parser.add_argument('archives', nargs='+', type=Path)
  parser.add_argument('--modes', default='short,settled,wide,near,broad,quiet,both,ramp,blend,soft,follow,coast,rising')
  parser.add_argument('--workers', type=int, default=2)
  args = parser.parse_args()
  args.output.mkdir(parents=True, exist_ok=True)
  jobs = [(p, args.logs, args.modes.split(',')) for p in args.archives]
  with ProcessPoolExecutor(args.workers) as pool:
    results = list(pool.map(compare, jobs))
  for idx, name in enumerate(('score', 'release')):
    write_results(args.output / (name + '.csv'), [r for pair in results for r in pair[idx]])
