"""Compare EPS forecasts from a snapshot, short histories, and delayed angle requests."""
import csv
from pathlib import Path
import numpy as np


def examples(path, horizon, *, causal=False):
  with np.load(path) as a:
    t, v, k, active, u, g, m, d, e, rate, pressed, lc, lb, rb = (
      a[n].astype(float) for n in 'T v k_meas tx_step_active tx_step_angle tx_step_gain mdps_ang_hold tq_s tq_eps rate pressed lcs lb rb'.split())
  valid = (v >= 90) & (abs(k) < .001) & (active == 2) & (lc == 0) & (lb == 0) & (rb == 0)
  valid &= (abs(d) < 60) & (pressed == 0) & (abs(u) < 3) & (g >= .85) & (g <= 1.)
  valid &= np.isfinite(t + u + g + m + d + e + rate)
  past = 20
  size = 1 + past + horizon
  width = past + 1 if causal else size
  count = np.convolve(valid.astype(int), np.ones(width, int), mode='valid')
  i = np.flatnonzero(count == width) + past
  i = i[i+horizon < len(t)]
  i = i[np.isfinite(e[i+horizon])]
  i = i[np.abs(t[i+horizon] - t[i-past] - .01*(past+horizon)) < .02]
  error = u - m
  x = [np.ones_like(i), e[i], e[i-2], e[i-5], rate[i], d[i], m[i], u[i]-u[i-5], error[i]]
  state = [s[i-lag] - s[i] for lag in (2, 5, 10, 15, 20) for s in (rate, d, m)]
  requests = [error[i-lag] for lag in (2, 5, 10, 15, 20)]
  gains = [error[i-lag] * (g[i-lag] - 1.) for lag in (0, 2, 5, 10, 15, 20)]
  return np.column_stack(x + state + requests + gains), e[i+horizon], t[i]


def predict(x, y, test, width):
  # Unpenalized mean, fixed regularization on standardized columns.
  avg = np.mean(x[:, 1:width], axis=0)
  scale = np.maximum(np.std(x[:, 1:width], axis=0), 1e-8)
  design = (x[:, 1:width] - avg) / scale
  beta = np.linalg.solve(design.T @ design + 10 * np.eye(width-1), design.T @ (y - y.mean()))
  return y.mean() + ((test[:, 1:width] - avg) / scale) @ beta


def evaluate(paths, holdout=()):
  for lag in (1, 3, 5, 10, 14, 20):
    sets = [examples(p, lag) for p in paths]
    trials = [(paths[a].stem, paths[b].stem, sets[a], sets[b]) for a, b in ((0, 1), (1, 0))]
    if holdout:
      pooled = tuple(np.concatenate(parts) for parts in zip(*sets, strict=True))
      for p in holdout:
        trials.append(('pooled', p.stem, pooled, examples(p, lag, causal=True)))
    for train, test, (x, y, _), (xx, yy, t) in trials:
      if train == 'pooled' and len(xx) < 100:
        print(f'{test} at {lag} ticks excluded ({len(xx)} rows)')
        continue
      if min(len(x), len(xx)) < 100:
        raise ValueError('insufficient straight samples')
      errors = [abs(predict(x, y, xx, n) - yy) for n in (9, 24, 29, 35)]
      snapshot, state, angle, gain = (np.mean(e) for e in errors)
      # Paired 2-second blocks for context, not independent drives.
      blocks = np.floor(t / 2)
      diff = [np.mean((errors[2] - errors[0])[blocks == b]) for b in np.unique(blocks)]
      yield dict(train=train, test=test, ticks=lag, n_train=len(x), n_eval=len(xx),
                 persistence=np.mean(abs(xx[:, 1]-yy)), snapshot=snapshot, state=state, angle=angle,
                 gain=gain, angle_vs_snapshot_pct=100*(angle/snapshot-1), blocks=len(diff),
                 improved_blocks=sum(value < 0 for value in diff))


if __name__ == '__main__':
  import argparse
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
