"""Compare light contact and first-tick driver priority separately on Phase 242 replays."""
import argparse
import csv
from pathlib import Path

import numpy as np

from tools.i6nv3_bench.phase242_return import compare


def authority(torque, pressed, wheel, lane, a, b):
  """Raw column signal, not SI units. A press overrides even below 180. No debounce for rising effort."""
  raw = abs(torque)
  if not all(np.isfinite(x).all() for x in (raw, wheel, a['bus'], b['bus'], a['gain'], b['gain'])):
    raise ValueError('missing torque, angle or gain')
  flags = pressed | a['driver_pressed'].astype(bool) | b['driver_pressed'].astype(bool)
  strict = flags | (raw >= 180)
  onset = strict & ~np.r_[True, strict[:-1]]
  gain_up = b['gain'] > a['gain'] + 1e-6
  proxy = b['gain'] * abs(b['bus']-wheel) - a['gain'] * abs(a['bus']-wheel)
  up = (proxy > 1e-6).any(axis=0)
  changed = (abs(b['bus']-a['bus']) > .05) | (abs(b['gain']-a['gain']) > 1e-6) | (a['bus_on'] != b['bus_on'])
  result = {'strict180': int(strict.sum()), 'strict180_gain_up': int((gain_up & strict).sum()),
            'strict180_proxy_up': int((strict & up).sum()), 'onset180_proxy_up': int((onset & up).sum()),
            'strict180_active_up': int((strict & b['bus_on'] & ~a['bus_on']).sum()),
            'indicator_or_lc': int(lane.sum()), 'indicator_or_lc_changed': int((lane & changed).sum())}
  for name, run in [('base', a), ('trial', b)]:
    prev = np.r_[0., run['gain'][:-1]]
    active_entry = onset & (prev > 0.) & (raw >= 180)
    result[name+'_entries'] = int(active_entry.sum())
    result[name+'_no_drop'] = int((active_entry & (run['gain'] >= prev-1e-6)).sum())
  for lo, hi in ((0, 60), (60, 120), (120, 180)):
    band = ~flags & (raw >= lo) & (raw < hi)
    result[f'proxy_up_{lo}_{hi}'] = int((up & band).sum())
  return result


if __name__ == '__main__':
  p = argparse.ArgumentParser(description=__doc__)
  p.add_argument('output')
  p.add_argument('rlogs', type=Path)
  p.add_argument('archives', nargs='+', type=Path)
  p.add_argument('--broad', action='store_true')
  args = p.parse_args()
  with open(args.output, 'w', newline='') as dest:
    for i, path in enumerate(args.archives):
      row = compare((path, args.rlogs / (path.stem+'.zst'), args.broad), audit=authority)
      if not i:
        writer = csv.DictWriter(dest, fieldnames=list(row))
        writer.writeheader()
      writer.writerow(row)
