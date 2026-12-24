"""Out-of-route EPS response check on route_extract + held CAN caches. Offline only."""
import argparse
import csv
from pathlib import Path
import numpy as np


def sample(path, lag):
  with np.load(path) as a:
    t, v, k, active, angle, gain, md, driver, eps, rate, pressed, lc, lb, rb = (
      a[n] for n in 'T v k_meas tx_step_active tx_step_angle tx_step_gain mdps_ang_hold tq_s tq_eps rate pressed lcs lb rb'.split())
  ok = (v >= 90) & (abs(k) < .001) & (active == 2) & (lc == 0) & (lb == 0) & (rb == 0)
  ok &= (np.abs(driver) < 60) & (pressed == 0) & (np.abs(angle) < 3) & (gain >= .85) & (gain <= 1.)
  ok &= np.isfinite(t + gain + md + driver + rate + eps)
  # Restrict targets and lagged inputs to one continuous period of assisted straight driving.
  width = lag + 6
  i = np.flatnonzero(np.convolve(ok.astype(int), np.ones(width, int), 'valid') == width) + 5
  i = i[(t[i + lag] - t[i - 5] < .013 * (width - 1)) & (t[i + lag] - t[i - 5] > .007 * (width - 1))]
  error = angle[i] - md[i]
  x = np.stack([np.ones(len(i)), eps[i], eps[i-2], eps[i-5], rate[i], driver[i], md[i],
                angle[i] - angle[i-5], error, (gain[i] - 1.) * error], axis=1)
  return x, eps[i+lag], gain[i]


def evaluate(paths):
  for lag in (1, 3, 5, 10, 14, 20):
    a, b = [sample(path, lag) for path in paths]
    for train, test in [(0, 1), (1, 0)]:
      x, y, g = (a, b)[train]
      xx, yy, _ = (a, b)[test]
      if min(len(x), len(xx)) < 100:
        raise ValueError('insufficient straight samples')
      def fit(n):
        beta, _, rank, _ = np.linalg.lstsq(x[:, :n], y, rcond=None)
        return np.mean(abs(yy - xx[:, :n] @ beta)), beta[-1], rank
      ordinary, _, _ = fit(9)
      full, coef, rank = fit(10)
      yield dict(train=paths[train].stem, test=paths[test].stem, ticks=lag, n_train=len(x), n_eval=len(xx),
                 varied=int(np.sum(g < .998)), distinct=len(np.unique(g)), rank=rank, mae_no_gain=ordinary,
                 mae_gain=full, delta_mae=full-ordinary, gain_slope=coef, sensitivity_at_cap=abs(coef)*.006)


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('routes', nargs=2, type=Path)
  parser.add_argument('--out', type=Path, required=True)
  args = parser.parse_args()
  rows = list(evaluate(args.routes))
  with args.out.open('w', newline='') as f:
    writer = csv.DictWriter(f, fieldnames=list(rows[0]))
    writer.writeheader()
    writer.writerows(rows)
