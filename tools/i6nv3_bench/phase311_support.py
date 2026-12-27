"""Count observed steering time separately from cruise, packet coverage and preview changes."""
import argparse
from pathlib import Path

import numpy as np

from tools.i6nv3_bench.phase247_replay import write_results

BANDS = ((110, 120), (120, 126), (126, 130), (130, np.inf))


def support(name, d):
  t, v = d['T'], d['v']
  if not len(t) or not np.isfinite(t).all() or not np.isfinite(v).all() or (np.diff(t) <= 0).any():
    raise ValueError('invalid time or speed')
  dt = np.diff(t, append=t[-1])
  dt[dt >= .035] = 0.
  engaged = d['can_valid'] & d['lat']
  cruise = d['cruise'] & engaged
  pedal_free = cruise & ~d['gas'] & ~d['brake']
  simple = pedal_free & ~d['lb'] & ~d['rb'] & (d['lcs'] == 0) & ~d['pressed'] & (abs(d['tq_s']) < 60.)
  wire = engaged & (d['tx_step_active'] == 2) & np.isfinite(d['tx_step_gain']) & (d['tx_step_gain'] > 0.)
  add = d['cc_corner_add']
  present = np.isfinite(add)
  for lo, hi in BANDS:
    band = (v >= lo) & (v < hi)
    masks = {'lat': engaged, 'wire': wire, 'cruise': cruise, 'pedal_free': pedal_free,
             'simple': simple, 'lead_known': simple & present, 'half_count': simple & present & (abs(add) >= .05)}
    yield {'segment': name, 'lower': lo, **{k+'_s': dt[band & m].sum() for k, m in masks.items()}}


def collect(paths):
  if len({p.stem for p in paths}) != len(paths):
    raise ValueError('duplicate segment')
  for path in paths:
    with np.load(path) as data:
      yield from support(path.stem, data)


if __name__ == '__main__':
  p = argparse.ArgumentParser(description=__doc__)
  p.add_argument('output', type=Path)
  p.add_argument('segments', type=Path, nargs='+')
  args = p.parse_args()
  write_results(args.output, list(collect(args.segments)))
