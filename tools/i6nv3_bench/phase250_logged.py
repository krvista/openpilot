"""Descriptive baseline from recorded steering messages, grouped by speed and turn direction."""
import argparse
from collections import defaultdict
from pathlib import Path

import numpy as np

from tools.i6nv3_bench.phase247_replay import write_results


def baseline(files):
  groups = defaultdict(list)
  for path in files:
    with np.load(path) as d:
      angle, sent, request = d['ang'], d['tx_step_angle'], d['cc_used']
      tq, v, gain = d['tq_s'], d['v'], d['tx_step_gain']
      valid = (d['can_valid'] & d['lat'] & (d['tx_step_active'] >= 0) & np.isfinite(gain) & np.isfinite(sent) &
               np.isfinite(angle) & np.isfinite(request) & np.isfinite(tq))
      lane = (d['lcs'] > 0) | d['lb'] | d['rb'] | (d['blink_state'] > 0)
      strict = d['pressed'] | ((d['hand_flags'].astype(int) & 2) != 0) | (abs(tq) >= 180)
      onset = strict & ~np.r_[True, strict[:-1]] & np.r_[False, np.diff(d['T']) <= .05]
      low = (d['tx_step_active'] != 2) | (gain < .2)
      active = (d['tx_step_active'] == 2) & (gain > 0)
      ordinary = valid & ~lane & ~strict
      light = ordinary & (d['hod'] >= 1) & (d['hod'] <= 4) & (abs(tq) < 120)
      same = ordinary & (abs(tq) >= 60) & (abs(request-angle) >= .5) & (tq*(request-angle) > 0)
      entry = light & (abs(request) > abs(angle) + 1) & (angle*request >= 0)
      unwind = ordinary & (abs(angle) >= 3) & (abs(request)+1 < abs(angle)) & (angle*request > 0)
      center = abs(d['ll_y_l'] + d['ll_y_r']) * 50
      clear = light & (d['lane_min'] >= .8) & np.isfinite(center)
      for label, lo, hi in [('15-30', 15, 30), ('30-60', 30, 60), ('60-80', 60, 80), ('80-110', 80, 110)]:
        band = (v >= lo) & (v < hi)
        for side, direction in [('all', np.ones(len(v), bool)), ('left', request > 0), ('right', request < 0)]:
          mask = band & direction & valid
          events = mask & onset & ~lane
          groups[label, side].append((center[clear & mask], {
            'valid': mask.sum(), 'lane': (mask & lane).sum(), 'light': (mask & light).sum(),
            'light_low': (mask & light & low).sum(), 'same': (mask & same).sum(),
            'same_low': (mask & same & low).sum(), 'entry': (mask & entry).sum(),
            'entry_low': (mask & entry & low).sum(), 'unwind': (mask & unwind).sum(),
            'extra_pull': (mask & unwind & active & ((sent-angle)*np.sign(angle)*gain > .01)).sum(),
            'onset': events.sum(), 'opposed_onset': (events & active & ((sent-angle)*np.sign(tq)*gain < -.01)).sum(),
          }))
  for (speed, direction), parts in groups.items():
    center = np.concatenate([x for x, _ in parts])
    counts = {k: sum(c[k] for _, c in parts) for k in parts[0][1]}
    yield dict(kph=speed, direction=direction, clear_samples=len(center),
               center_p95_cm=round(np.percentile(center, 95), 2) if len(center) else None, **counts)


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('output', type=Path)
  parser.add_argument('files', nargs='+', type=Path)
  args = parser.parse_args()
  write_results(args.output, list(baseline(args.files)))
