"""Replay the fitted timing trial on disjoint routes. Branch only after an actual change on the wire."""
import argparse
import csv
from concurrent.futures import ProcessPoolExecutor
from contextlib import contextmanager
from functools import partial
from pathlib import Path
from unittest.mock import patch

import numpy as np

from tools.i6nv3_bench import phase253_stress as stress
from tools.i6nv3_bench.phase247_replay import chain, samples, write_results
from tools.i6nv3_bench.phase266_equivalence import validate_source
from tools.i6nv3_bench.phase272_boundary import summarize as boundary
from tools.i6nv3_bench.phase280_coverage import coverage
from tools.i6nv3_bench.phase287_adapt import MODES, adaptive, fit


@contextmanager
def experiment(mode, replay, *, calibration):
  _, cd, _ = replay.rc.load_e184().mk_controls()
  count = [0]
  with patch.object(cd.Controls, '_anticipate', adaptive(cd, mode, calibration, count)):
    yield count


def paired_replay(path, log_path, data, mode, calibration):
  models = samples(str(log_path))
  start, end = validate_source(data, models[0])

  def play():
    return chain.run(str(path), win=f'{start}:{end}', models=models, replay_can_valid=True)

  chain.rc.load_e184()
  base = play()
  with experiment(mode, chain, calibration=calibration) as count:
    trial = play()
  if not np.array_equal(base['idx'], np.arange(start, end)) or not np.array_equal(trial['idx'], base['idx']):
    raise ValueError('unpaired replay indices')
  return base, trial, count[0]


def compare(path, logs, mode, calibration):
  with np.load(path) as data:
    base, trial, used = paired_replay(path, logs / (path.stem+'.zst'), data, mode, calibration)
    row = coverage(path.stem, mode, data['ang'], base, trial)
    delta = abs(base['bus']-trial['bus'])
    idx = base['idx']
    row.update(used=used, max_angle_deg=round(float(delta.max()), 3),
               blinker_changed=int(((delta > .05) & (data['lb'][idx] | data['rb'][idx] | (data['lcs'][idx] != 0))).sum()),
               driver_changed=int(((delta > .05) & (data['pressed'][idx] | (abs(data['tq_s'][idx]) >= 180))).sum()))
    return row


def challenge(job, mode, calibration):
  path, logs, index, pattern = job
  with patch.object(stress, 'experiment', partial(experiment, calibration=calibration)):
    rows = stress.simulate((path, logs, index), candidate=mode, from_start=True, pattern=pattern)
  if not all(row['prior_changed'] for row in rows):
    raise ValueError('missing exposure at intervention')
  return rows


def event_summary(rows):
  """Reject unmatched branches. A zero residual can still hide a larger first step."""
  if not all(int(r['prior_changed']) == 1 for r in rows):
    raise ValueError('unexposed intervention')
  edges = boundary(rows)
  if len({r['candidate'] for r in edges}) != 1:
    raise ValueError('mixed trials')
  sites = {(r['segment'], int(r['index'])) for r in edges}
  for pattern in sorted({r['pattern'] for r in edges}):
    if {(r['segment'], r['index']) for r in edges if r['pattern'] == pattern} != sites:
      raise ValueError('unmatched intervention sites')
    for kind, events in (('driver', ('positive', 'negative')), ('indicator', ('left', 'right'))):
      group = [r for r in rows if r['pattern'] == pattern and r['event'] in events]
      values = np.array([[float(r[k]) for k in ('step_delta_deg', 'gain_step_delta', 'effort_step_1', 'effort_step_2')] for r in group])
      if not np.isfinite(values).all():
        raise ValueError('invalid intervention step')
      result = {k: sum(int(r[k]) for r in group) for k in ('first', 'changed', 'up', 'gain_up', 'active_up')}
      result.update(angle_jump=int((values[:, 0] > 1e-6).sum()), gain_jump=int((values[:, 1] > 1e-6).sum()),
                    effort_jump=int((values[:, 2:] > 1e-6).any(axis=1).sum()))
      yield {'mode': group[0]['candidate'], 'pattern': pattern, 'kind': kind, 'events': len(group), 'ticks': 50*len(group),
             'status': 'hold' if any(result.values()) else 'pass', **result}


def main():
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('output', type=Path)
  parser.add_argument('calibration', type=Path)
  parser.add_argument('logs', type=Path)
  parser.add_argument('archives', nargs='+', type=Path)
  parser.add_argument('--mode', choices=MODES, default='retime')
  parser.add_argument('--workers', type=int, default=2)
  parser.add_argument('--sites', type=Path, help='challenge the indices identified by an earlier paired run')
  parser.add_argument('--patterns', nargs='+', choices=('sustained', 'pulse', 'immediate'), default=['sustained', 'immediate'])
  args = parser.parse_args()
  paths = {p.stem: p for p in args.archives}
  with args.calibration.open(newline='') as f:
    training = list(csv.DictReader(f))
  if len(paths) != len(args.archives) or {name.split('_')[0] for name in paths} & {r['segment'].split('_')[0] for r in training}:
    parser.error('duplicate segment or overlap with training routes')
  settings = {'mode': args.mode, 'calibration': fit(training)}
  with ProcessPoolExecutor(args.workers) as pool:
    if args.sites:
      with args.sites.open(newline='') as f:
        rows = list(csv.DictReader(f))
      if len(rows) != len(paths) or {r['segment'] for r in rows} != set(paths) or any(r['mode'] != args.mode for r in rows):
        parser.error('unmatched segments or wrong mode for challenge')
      sites = [r['challenge'].split(':') for r in rows if r['challenge']]
      if not sites:
        parser.error('no actual wire change to challenge')
      if any(row['challenge'] and row['challenge'].split(':')[0] != row['segment'] for row in rows):
        parser.error('challenge does not match segment')
      jobs = [(paths[name], args.logs, int(i), pattern) for pattern in args.patterns for name, i in sites]
      out = [r for batch in pool.map(partial(challenge, **settings), jobs) for r in batch]
      write_results(args.output.with_suffix('.summary.csv'), list(event_summary(out)))
    else:
      out = list(pool.map(partial(compare, logs=args.logs, **settings), args.archives))
  write_results(args.output, out)


if __name__ == '__main__':
  main()
