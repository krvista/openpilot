"""Phase 226. Compare sustained crossings of the command, packed angle and measured wheel.
These are logged signal offsets, not the time of the physical road's turn or actuator delay.
"""
import argparse
import csv
import sys
from pathlib import Path

import numpy as np


def crossing(t, signal, threshold, hold=.15):
  """First rising crossing staying above threshold for hold seconds, linearly interpolated."""
  for i in np.flatnonzero((signal[:-1] < threshold) & (signal[1:] >= threshold)) + 1:
    end = t.searchsorted(t[i] + hold)
    if end < len(t) and np.all(signal[i:end + 1] >= threshold):
      return t[i-1] + (t[i] - t[i-1]) * (threshold - signal[i-1]) / (signal[i] - signal[i-1])
  return None


def events(d, threshold=5.):
  """Candidate command passes +/-5 wheel degrees from a near-straight approach."""
  t, cmd, bus, wheel = (d[k] for k in ('T', 'cc_used', 'tx_step_angle', 'ang'))
  clean = (d['lat'] & (d['tx_step_active'] == 2) & (d['tx_step_gain'] > 0) & (d['v'] >= 30)
           & ~d['pressed'] & (abs(d['tq_s']) < 120) & ~d['lb'] & ~d['rb'] & (d['lcs'] == 0)
           & np.isfinite(cmd) & np.isfinite(bus) & np.isfinite(wheel))
  for side in (-1, 1):
    x = side * cmd
    last = -np.inf
    for i in np.flatnonzero((x[:-1] < threshold) & (x[1:] >= threshold)) + 1:
      if t[i] - last < 2. or t[i] - t[0] < 1. or t[-1] - t[i] < 1.:
        continue
      w = slice(t.searchsorted(t[i] - 1.), t.searchsorted(t[i] + 1.))
      dt = np.diff(t[w])
      if not clean[w].all() or not ((dt > 0) & (dt < .035)).all():
        continue
      if np.max(abs(cmd[w][:20])) >= threshold / 2 or np.max(abs(wheel[w][:20])) >= threshold / 2:
        continue
      a, b, c = (crossing(t[w], side * y[w], threshold) for y in (cmd, bus, wheel))
      if a is None or abs(a - t[i]) > .035:
        continue
      last = a
      yield dict(sec=round(float(a - t[0]), 3), side='left' if side > 0 else 'right', kph=round(float(d['v'][i]), 1),
                 request_to_bus_ms=None if b is None else round(float((b - a) * 1000), 1),
                 bus_to_wheel_ms=None if b is None or c is None else round(float((c - b) * 1000), 1))


if __name__ == '__main__':
  p = argparse.ArgumentParser(description=__doc__)
  p.add_argument('archives', nargs='+')
  args = p.parse_args()
  writer = csv.DictWriter(sys.stdout, fieldnames=['segment', 'sec', 'side', 'kph', 'request_to_bus_ms', 'bus_to_wheel_ms'])
  writer.writeheader()
  for file in args.archives:
    with np.load(file) as data:
      for row in events(data):
        writer.writerow(dict(segment=Path(file).stem, **row))
