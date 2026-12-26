"""Aggregate paired scorecards. No candidate is automatically approved for vehicle use."""
import csv
import sys
from collections import defaultdict
from pathlib import Path


def summarize(rows, windows):
  groups = defaultdict(list)
  seen = set()
  for row in rows:
    identity = row['mode'], row['segment']
    if identity in seen:
      raise ValueError(f'duplicate replay {identity}')
    seen.add(identity)
    groups[row['mode']].append(row)
  for name, samples in sorted(groups.items()):
    if any(('base', r['segment']) not in seen for r in samples):
      raise ValueError('missing reference')
    events = [w for w in windows if w['mode'] == name]
    result = {'mode': name, 'segments': len(samples)}
    for key in ('frames', 'skipped', 'tx_samples', 'tx_exact', 'tx_active_diff', 'changed', 'tx_changed_unmatched',
                'strict', 'strict_up', 'strict_oppose_up', 'weak_oppose_up', 'gain_up_strict', 'active_up_strict',
                'invalid_change', 'lane', 'lane_change', 'lane_near_change', 'light', 'same', 'entry', 'exit', 'onset'):
      result[key] = sum(int(r[key]) for r in samples)
    result['peak_step_worse_segments'] = sum(float(r['b_peak_step']) > float(r['a_peak_step']) for r in samples)
    result['windows'] = len(events)
    for p in ['a_', 'b_']:
      for key in ('light_low', 'same_low', 'entry_low', 'exit_pull', 'opposed_onset', 'strict_oppose_sum'):
        result[p+key] = round(sum(float(r[p+key]) for r in samples), 4)
      result[p+'missed'] = sum(int(w[p+'steady_ms']) < 0 for w in events)
      result[p+'drops'] = sum(int(w[p+'drops']) for w in events)
    for sign, key in ((1, 'faster'), (-1, 'slower')):
      result[key] = sum(sign * (int(w['a_steady_ms']) - int(w['b_steady_ms'])) > 0 for w in events
                        if min(int(w['a_steady_ms']), int(w['b_steady_ms'])) >= 0)
    yield result


if __name__ == '__main__':
  score, release, output = map(Path, sys.argv[1:])
  with score.open() as f, release.open() as g:
    summary = list(summarize(csv.DictReader(f), list(csv.DictReader(g))))
  with output.open('w', newline='') as dest:
    writer = csv.DictWriter(dest, fieldnames=summary[0])
    writer.writeheader()
    writer.writerows(summary)
