"""Per-speed paired inward and wheel-signal review. Does not authorize any on-road tuning."""
import argparse
import csv
from collections import defaultdict
from pathlib import Path

import numpy as np

from tools.i6nv3_bench.phase247_replay import write_results
from tools.i6nv3_bench.phase313_inside import KEYS, MODES, TEST_SPEEDS, roads


def review(rows):
  expected = {tuple(map(str, case)): lag for case, lag in roads()}
  groups = defaultdict(dict)
  baseline = {}
  modes, responses = set(), set()
  for row in rows:
    key = tuple(str(row[k]) for k in KEYS)
    mode, part = row['mode'], row['window']
    if mode not in MODES or key not in expected or float(row['lag']) != expected[key]:
      raise ValueError('unexpected comparison')
    modes.add(mode)
    responses.add(float(row['response']))
    if part in groups[mode, key]:
      raise ValueError('duplicate window')
    groups[mode, key][part] = row
    ref = {k: v for k, v in row.items() if k.startswith('base_')}
    if baseline.setdefault((key, part), ref) != ref:
      raise ValueError('baseline mismatch')
    if not all(np.isfinite(float(v)) for k, v in row.items()
               if k not in ('mode', 'window', 'model', 'scene') and not (k.endswith('_reverse') and key[-1] == 'clear')):
      raise ValueError('invalid metric')
  if not modes or len(responses) != 1:
    raise ValueError('empty or mixed comparison')
  for mode in sorted(modes):
    for speed in TEST_SPEEDS:
      cases = []
      for key in expected:
        if int(key[0]) != speed:
          continue
        parts = groups[mode, key]
        required = {'before', 'bend', 'reverse'} if key[-1] == 's_curve' else {'before', 'bend'}
        if set(parts) != required:
          raise ValueError('incomplete windows')
        cases.append(parts)
      first = [c['before'] for c in cases]
      exposure = sum(int(r['changed']) > 0 for r in first)
      exposed_before = sum(int(r['before_changed']) > 0 for r in first)
      inside = [max(float(r['added_inside_cm']) for r in c.values()) for c in cases]
      delta = [float(r['trial_rms'])-float(r['base_rms']) for r in first]
      signal = sum(int(r['signal']) for r in first)
      yield {'mode': mode, 'speed': speed, 'cases': len(first), 'exposed': exposure, 'before_changed': exposed_before,
             'signal': signal, 'active_diff': sum(int(r['active_diff']) for r in first),
             'rms_delta_cm': np.mean(delta), 'improved': sum(d < -1e-6 for d in delta),
             'added_inside': sum(x > 1e-6 for x in inside), 'max_added_cm': max(inside),
             'pre_inward': sum(int(r['inside_ticks']) > 0 for r in first),
             'max_pre_cm': max(float(r['added_inside_cm']) for r in first),
             'new_inside_cm': max(float(r['new_inside_cm']) for c in cases for r in c.values()),
             'signal_and_better_no_cut': sum(int(r['signal']) and int(r['before_changed']) > 0 and
                                             x <= 1e-6 and d < -1e-6 and not int(r['active_diff'])
                                             for r, x, d in zip(first, inside, delta, strict=True))}


if __name__ == '__main__':
  p = argparse.ArgumentParser(description=__doc__)
  p.add_argument('source', type=Path)
  p.add_argument('output', type=Path)
  args = p.parse_args()
  with args.source.open(newline='') as f:
    write_results(args.output, list(review(csv.DictReader(f))))
