"""Compare hypothetical fixed left/right curbs on the decoded Phase 313 drives."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from tools.i6nv3_bench.phase247_replay import write_results
from tools.i6nv3_bench.phase313_inside import KEYS, MODES, drive, roads
from tools.i6nv3_bench.phase316_clearance import Boundary, check_road, check_side, paired_extents

# Explicit synthetic dimensions only. Neither a vehicle calibration nor a real curb measurement.
LANE, PAINT = 3.60, .15
CLEAR = Boundary((LANE-PAINT)/2, 'clear')
CURB = Boundary(CLEAR.paint, 'curb', (LANE+PAINT)/2)


def score(case, lag, mode, reference, candidate):
  base, bus, _ = reference
  trial, sent, used = candidate
  if (case, lag) not in roads() or mode not in MODES:
    raise ValueError('unexpected experiment')
  size = 2640 if case[-1] == 's_curve' else 1200
  if base['t'].shape != (size,) or base['t'][0] != 0.:
    raise ValueError('incomplete road')
  if (bus.shape != sent.shape or bus.shape != (len(base['t']), 8) or not np.isfinite([bus, sent]).all()
      or not np.array_equal(bus[:, 7], sent[:, 7])):
    raise ValueError('unmatched bus or activation')
  changed = (abs(sent[:, 5:]-bus[:, 5:]) > 1e-6).any(axis=1)
  if ((not used and changed.any()) or (not changed.any() and any(not np.array_equal(base[k], trial[k]) for k in ('e', 'psi')))):
    raise ValueError('unexplained trajectory change')
  extents = paired_extents(base, trial, half_width=1., front=3., rear=3., reserve=.10)
  region = slice(350, None if case[-1] == 's_curve' else 1000)
  rms = [float(np.sqrt(np.mean((x['e'][region]*100)**2))) for x in (base, trial)]
  result = dict(zip(KEYS, case, strict=True), lag=lag, mode=mode, used=used, changed=int(changed.sum()),
                base_rms=rms[0], trial_rms=rms[1], improved=int(rms[1] < rms[0]-1e-6),
                clear_ok=check_road(extents, CLEAR, CLEAR), left_curb_ok=check_road(extents, CURB, CLEAR),
                right_curb_ok=check_road(extents, CLEAR, CURB), both_curbs_ok=check_road(extents, CURB, CURB))
  for side, name in ((-1, 'left'), (1, 'right')):
    a, b = extents[side]
    stats = check_side(CLEAR, a, b)
    result.update({name+'_'+k: v for k, v in stats.items() if k != 'geometry_ok'})
    result[name+'_trial_face_mm'] = (CURB.face-b.max())*1000.
    result[name+'_loss_s'] = float(base['t'][np.argmax(b-a)]) if stats['loss_mm'] else ''
  # Width sensitivity only. Do not feed the trace back as if driven on another road.
  result['min_width_m'] = PAINT + 2*max(x.max() for pair in extents.values() for x in pair)
  return result


def compare(job):
  case, lag = job
  ref = drive(case, lag)
  return [score(case, lag, mode, ref, drive(case, lag, mode)) for mode in MODES]


if __name__ == '__main__':
  p = argparse.ArgumentParser(description=__doc__)
  p.add_argument('output', type=Path)
  p.add_argument('--workers', type=int, default=3)
  args = p.parse_args()
  with ProcessPoolExecutor(args.workers) as pool:
    write_results(args.output, [row for pair in pool.map(compare, roads()) for row in pair])
