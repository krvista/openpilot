"""Compare paired simulation results by speed, including the upper tail of peak lateral jerk."""
import argparse
import csv

import numpy as np


def review(x, bends):
  timing = ('entry_ms', 'reverse_ms') if bends else ('abs_wheel_ms', 'abs_mid_ms')
  metrics = ('rms_cm', 'peak_cm', *timing, 'jerk_peak')
  if not len(x) or not all(np.isfinite(x[p+k]).all() for k in metrics for p in ('base_', 'trial_')):
    raise ValueError('incomplete simulation data')
  a, b = x['base_jerk_peak'], x['trial_jerk_peak']
  if np.any(a <= 0):
    raise ValueError('invalid reference peak')
  mean_pct = 100 * (b.mean()/a.mean()-1)
  p95_pct = np.percentile(100 * (b/a-1), 95)
  peak_delta = max(b-a)
  jerk_ok = mean_pct <= 1 and p95_pct <= 5 and peak_delta <= .10
  row = {'n': len(x), 'mean_pct': mean_pct, 'p95_pct': p95_pct, 'peak_delta': peak_delta, 'jerk_ok': jerk_ok}
  for k in metrics:
    old, new = x['base_'+k], x['trial_'+k]
    row['base_'+k], row['trial_'+k] = old.mean(), new.mean()
    row['worse_'+k] = int((new > old + 1e-6).sum())
  row['paired_ok'] = bool(jerk_ok and row['trial_peak_cm'] <= row['base_peak_cm'] and
                          all(row['trial_'+k] < row['base_'+k] for k in ('rms_cm', *timing)))
  return row


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('prefix')
  args = parser.parse_args()
  rows = []
  for scene in ('s', 'curve'):
    data = np.genfromtxt(f'{args.prefix}-{scene}.csv', delimiter=',', names=True, encoding='utf-8', dtype=None)
    for speed in [0, *np.unique(data['kph'])]:
      part = data if not speed else data[data['kph'] == speed]
      rows.append(dict(scene=scene, kph=speed, **review(part, scene == 's')))
  with open(f'{args.prefix}-review.csv', 'w', newline='') as f:
    writer = csv.DictWriter(f, fieldnames=list(dict.fromkeys(k for row in rows for k in row)))
    writer.writeheader()
    writer.writerows(rows)
