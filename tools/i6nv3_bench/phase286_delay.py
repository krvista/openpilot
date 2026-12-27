"""Offline wheel response timing from paired high-speed log windows. Never writes vehicle parameters."""
import argparse
import csv
from pathlib import Path

import numpy as np

LAGS = np.arange(31)
SPAN = 200
DIFF = 12


def estimate(t, sent, wheel, second):
  """Align increments, not absolute angles. The lag includes clocks, filters and sensors."""
  if len(t) < 2 or any(x.shape != t.shape or x.ndim != 1 or not np.isfinite(x).all() for x in (sent, wheel, second, t)):
    return None
  dt = np.diff(t)
  if (dt <= 0).any() or dt.max() >= .035 or t[-1]-t[0] < 2.-1e-7:
    return None
  grid = t[-1]+np.arange(-SPAN, 1)*.01
  u, a, b = [np.interp(grid, t, x) for x in (sent, wheel, second)]
  if min(np.ptp(x) for x in (u, a, b)) < 1.:
    return None
  # Every lag has the same set of wheel samples. No wraparound across the boundary.
  inc = [x[DIFF:]-x[:-DIFF] for x in (u, a, b)]
  j = np.arange(LAGS[-1], len(inc[0]))
  inputs = inc[0][j[None, :]-LAGS[:, None]]
  inputs -= inputs.mean(axis=1, keepdims=True)
  ref = np.array([x[j] for x in inc[1:]])
  ref -= ref.mean(axis=1, keepdims=True)
  if min(inputs.std(axis=1).min(), ref.std(axis=1).min()) < .07:
    return None
  corr = (ref @ inputs.T) / np.outer(np.linalg.norm(ref, axis=1), np.linalg.norm(inputs, axis=1))
  tops = np.argmax(corr, axis=1)
  quality = float(corr.max(axis=1).min())
  if quality < .75 or min(tops) == 0 or max(tops) == LAGS[-1] or abs(int(tops[0])-int(tops[1])) > 5:
    return None
  if np.min(corr.max(axis=1)-corr[:, 0]) < .04:
    return None
  return int(tops[0])*10, int(tops[1])*10, round(quality, 5)


def windows(d, name, *, speed_range=(75., 115.), cruise_only=False):
  t = d['T']
  v, tq, u, a, b = (d[k] for k in ('v', 'tq_s', 'tx_step_angle', 'ang', 'mdps_ang2_hold'))
  lo, hi = speed_range
  if not 75. <= lo < hi <= 130.:
    raise ValueError('invalid observation range')
  valid = ((v >= lo) & (v < hi) & d['can_valid'] & d['lat'] & (d['tx_step_active'] == 2) & (d['tx_step_gain'] >= .9)
           & (abs(tq) < 60) & ~d['pressed'] & ((d['hand_flags'] & 3) == 0) & ~d['lb'] & ~d['rb'] & (d['lcs'] == 0)
           & (d['lane_min'] >= .8) & ~d['rain_act'] & (d['rain_w'] == 0.) & ~d['tx_reject'].astype(bool)
           & (d['mdps_ang2_age'] >= 0.) & (d['mdps_ang2_age'] < 35.) & (abs(a-b) < 1.5))
  if cruise_only:
    valid &= d['cruise'] & ~d['gas'] & ~d['brake']
  if t.ndim != 1 or not np.isfinite(t).all() or np.any(np.diff(t) <= 0):
    raise ValueError(f'{name}: invalid timeline')
  start = 0
  for end in range(len(t)):
    if not valid[end] or (end and t[end]-t[end-1] >= .035):
      start = end+1
    elif t[end]-t[start] >= 2.:
      sl = slice(start, end+1)
      fit = estimate(t[sl], u[sl], a[sl], b[sl])
      if fit is not None:
        primary, secondary, quality = fit
        yield {'segment': name, 'end_s': round(t[end]-t[0], 3), 'kph': round(float(np.median(v[sl])), 2),
                   'angle_span': round(float(np.ptp(a[sl])), 2), 'first_ms': primary, 'second_ms': secondary, 'correlation': quality}
        start = end+1
      else:
        start = int(t.searchsorted(t[start]+.25))


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('output', type=Path)
  parser.add_argument('archives', type=Path, nargs='+')
  args = parser.parse_args()
  if len({f.stem for f in args.archives}) != len(args.archives):
    parser.error('duplicate segment')
  rows = []
  for file in sorted(args.archives):
    with np.load(file) as data:
      rows.extend(windows(data, file.stem))
  if not rows:
    raise SystemExit('no usable paired windows')
  with args.output.open('w', newline='') as handle:
    writer = csv.DictWriter(handle, fieldnames=rows[0])
    writer.writeheader()
    writer.writerows(rows)
