"""Offline sensitivity of EPS forecasts to a driver-torque threshold crossing."""
import argparse
import csv
from pathlib import Path
import numpy as np

if __package__:
  from .eps_history import examples, predict
else:
  from eps_history import examples, predict


def evaluate(paths, holdout):
  for horizon in (10, 14, 20):
    sets = [examples(p, horizon) for p in paths]
    pooled = tuple(np.concatenate(parts) for parts in zip(*sets, strict=True))
    trials = [(paths[a].stem, paths[b], sets[a]) for a, b in ((0, 1), (1, 0))]
    trials.extend(('pooled', p, pooled) for p in holdout)
    for train, path, (x, y, _) in trials:
      xx, yy, times = examples(path, horizon, causal=True)
      with np.load(path) as data:
        t, driver, pressed = data['T'], data['tq_s'], data['pressed']
      if np.any(np.diff(t) < 0):
        raise ValueError('timestamps must be ordered')
      if not len(xx):
        continue
      active = ((abs(driver) >= 60) | (pressed == 1)).astype(int)
      idx = np.searchsorted(t, times)
      # Use the first threshold crossing after each forecast for labeling only.
      next_active = np.minimum.accumulate(np.where(active, np.arange(len(t)), len(t))[::-1])[::-1]
      onset = next_active[idx]
      keep = (onset <= idx + horizon) & (idx + horizon < len(t))
      delta = [abs(predict(x, y, xx, n)-yy) for n in (9, 29)]
      for label, mask in [('threshold', keep), ('quiet', ~keep)]:
        a, b = (np.mean(err[mask]) if mask.any() else None for err in delta)
        yield dict(train=train, test=path.stem, ticks=horizon, group=label, n=int(mask.sum()),
                   crossings=len(np.unique(onset[mask])) if label == 'threshold' else 0,
                   snapshot=a, angle=b, pct=100*(b/a-1) if a else None)


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('routes', nargs=2, type=Path)
  parser.add_argument('--holdout', nargs='*', type=Path, default=[])
  parser.add_argument('--out', type=Path, required=True)
  args = parser.parse_args()
  if len({p.resolve() for p in args.routes + args.holdout}) != 2 + len(args.holdout):
    parser.error('each route must be unique')
  rows = list(evaluate(args.routes, args.holdout))
  with args.out.open('w', newline='') as f:
    writer = csv.DictWriter(f, fieldnames=list(rows[0]))
    writer.writeheader()
    writer.writerows(rows)
