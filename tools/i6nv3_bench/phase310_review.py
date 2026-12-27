"""Require paired speed/shape cases, post-packer exposure and complete intervention branches."""
import argparse
import csv
from collections import defaultdict
from pathlib import Path

import numpy as np

from tools.i6nv3_bench.phase247_replay import write_results
from tools.i6nv3_bench.phase295_curves import KEYS
from tools.i6nv3_bench.phase298_handoff import EVENTS, cases
from tools.i6nv3_bench.phase307_wire import validation_cases


def identity(row):
  return tuple(str(row[k]) for k in KEYS)


def road_review(rows, validation=False):
  """Summarize each speed and shape separately. No pooled mean can qualify an exposed group."""
  expected = {tuple(map(str, c)): lag for c, lag in (validation_cases() if validation else cases())}
  groups = defaultdict(list)
  seen = set()
  references = {}
  for row in rows:
    case, mode = identity(row), row['mode']
    if case not in expected or float(row['lag']) != expected[case] or (case, mode) in seen:
      raise ValueError('unexpected or duplicate case')
    seen.add((case, mode))
    ref = {key: value for key, value in row.items() if key.startswith('base_') or key in ('ticks', 'response')}
    if references.setdefault(case, ref) != ref:
      raise ValueError('reference mismatch')
    groups[mode, row['kph'], row['scene']].append(row)
  modes = {m for _, m in seen}
  if not modes or len(seen) != len(expected)*len(modes) or len({r['response'] for r in references.values()}) != 1:
    raise ValueError('incomplete or mixed road suite')
  for (mode, speed, scene), batch in sorted(groups.items()):
    def values(key, batch=batch):
      x = np.array([float(r[key]) for r in batch])
      if not np.isfinite(x).all():
        raise ValueError('invalid measurement')
      return x

    metrics = ['onset', 'mid'] + (['reverse'] if scene == 's_curve' else [])
    delta = {k: float(np.mean(abs(values('trial_'+k))-abs(values('base_'+k)))) for k in (*metrics, 'rms', 'peak')}
    a, b = values('base_jerk'), values('trial_jerk')
    if a.min() <= 0 or (values('changed') < 0).any() or (values('changed') > values('ticks')).any():
      raise ValueError('invalid jerk or exposure')
    mean, tail, worst = 100*(b.mean()/a.mean()-1), np.percentile(100*(b/a-1), 95), max(b-a)
    exposed = np.count_nonzero(values('changed'))
    ok = (exposed == len(batch) and not values('active_delta').any() and not values('passive').any() and
          all(delta[k] < 0 for k in (*metrics, 'rms')) and delta['peak'] <= 0 and mean <= 1 and tail <= 5 and worst <= .1)
    yield {'mode': mode, 'speed': speed, 'scene': scene, 'cases': len(batch), 'exposed': exposed,
           'status': 'unexposed' if not exposed else 'pass' if ok else 'hold',
           'delta_reverse_ms': delta.pop('reverse', ''), 'delta_onset_ms': delta['onset'], 'delta_mid_ms': delta['mid'],
           'delta_rms_cm': delta['rms'], 'delta_peak_cm': delta['peak'], 'mean_pct': mean, 'p95_pct': tail, 'peak_delta': worst}


def event_review(sites, rows):
  expected = {tuple(map(str, c)) for c, _ in cases()}
  groups = defaultdict(list)
  forks = defaultdict(set)
  coverage = {}
  for site in sites:
    case, mode = identity(site), site['mode']
    if (case, mode) in coverage or case not in expected or int(site['changed']) < 0:
      raise ValueError('unexpected site')
    coverage[case, mode] = int(site['changed'])
  modes = {m for _, m in coverage}
  if not modes or len(coverage) != len(expected)*len(modes):
    raise ValueError('incomplete sites')
  for row in rows:
    key = identity(row), row['mode']
    event, pattern = row['event'], row['pattern']
    fork = forks[key, int(row['index'])]
    if not coverage.get(key) or (pattern, event) in fork or (pattern, event) not in EVENTS:
      raise ValueError('duplicate, unexpected or unexposed event')
    fork.add((pattern, event))
    kind = 'driver' if event in ('positive', 'negative') else 'indicator'
    groups[row['mode'], pattern, kind].append(row)
  if (any(len(group) != len(EVENTS) for group in forks.values()) or
      {key for key, _ in forks} != {k for k, v in coverage.items() if v}):
    raise ValueError('missing branch')
  for (mode, pattern, kind), batch in sorted(groups.items()):
    counts = {k: sum(int(r[k]) for r in batch) for k in ('clean', 'within', 'changed', 'late', 'oppose_ticks', 'new_opposition', 'active_up')}
    maxima = {k: max(float(r[k]) for r in batch) for k in ('last', 'peak_deg', 'peak_gain', 'oppose_peak', 'oppose_area')}
    if not all(np.isfinite(float(r[k])) for r in batch for k in maxima):
      raise ValueError('invalid event')
    yield {'mode': mode, 'pattern': pattern, 'kind': kind, 'events': len(batch), **counts, **maxima}


def read_csv(path):
  with path.open(newline='') as f:
    return list(csv.DictReader(f))


if __name__ == '__main__':
  p = argparse.ArgumentParser(description=__doc__)
  p.add_argument('data', type=Path)
  p.add_argument('output', type=Path)
  group = p.add_mutually_exclusive_group()
  group.add_argument('--validation', action='store_true')
  group.add_argument('--sites', type=Path)
  args = p.parse_args()
  source = read_csv(args.data)
  results = event_review(read_csv(args.sites), source) if args.sites else road_review(source, args.validation)
  write_results(args.output, list(results))
