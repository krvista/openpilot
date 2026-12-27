"""Matched whole-segment replay. Include the switch, planner state and post-lane-change history."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from unittest.mock import patch

import numpy as np

from tools.i6nv3_bench.phase247_replay import chain, samples, write_results
from tools.i6nv3_bench.phase266_equivalence import validate_source
from tools.i6nv3_bench.phase295_curves import method_for


def after(mask, ticks):
  """Mark current and recent samples. Never wrap a trailing signal onto the beginning."""
  i = np.arange(len(mask))
  return i - np.maximum.accumulate(np.where(mask, i, -ticks-1)) <= ticks


def pto_stages(cc):
  # Later stages may still change the bus angle. Only compare this stage with its own outgoing state.
  before, after = cc.pto_b_last_c, cc.pto_bus_last_c
  valid = before is not None and after is not None
  if valid and before + cc.pto_c != after:
    raise ValueError('inconsistent Phase 182 trace')
  return valid, before or 0, cc.pto_c


def pto_trace():
  # Phase 182 records the incoming message angle in tenths of a degree, or None when inactive.
  rows = []

  def capture(_, cc):
    rows.append(pto_stages(cc))

  return rows, capture


def audit(data, base, trial):
  idx = base['idx']
  if not np.array_equal(idx, trial['idx']) or not len(idx) or not (np.diff(idx) == 1).all():
    raise ValueError('unpaired replay')
  for r in (base, trial):
    if not all(r[k].shape == idx.shape and np.isfinite(r[k]).all() for k in ('bus', 'bus_on', 'gain', 'add', 'cmd', 'ccrc', 'pto_valid', 'before', 'shift')):
      raise ValueError('invalid comparison')
  speed = data['v'][idx]
  high = (speed >= 115) & data['lat'][idx] & data['can_valid'][idx]
  target = high & (speed >= 126) & (speed < 130)
  cruise = data['cruise'][idx]
  blink = data['lb'][idx] | data['rb'][idx]
  plan = data['lcs'][idx] != 0
  signal = blink | plan
  protected = after(signal, 100)
  driver = data['pressed'][idx] | (abs(data['tq_s'][idx]) >= 180)
  diff = (abs(base['bus']-trial['bus']) > .05) | (abs(base['gain']-trial['gain']) > 1e-6) | (base['bus_on'] != trial['bus_on'])
  msg = trial['ccrc'] != base['ccrc']
  head = abs(trial['add']-base['add']) > 1e-7
  cmd_delta = abs(trial['cmd']-base['cmd'])
  def increases(values):
    return np.diff(values, prepend=values[0])
  jump = (abs(increases(trial['bus'])) > abs(increases(base['bus'])) + 1e-5)
  jump |= abs(increases(trial['gain'])) > abs(increases(base['gain'])) + 1e-6
  valid = base['pto_valid'] & trial['pto_valid']
  before = valid & (base['before'] != trial['before'])
  outgoing = base['before'] + base['shift']
  after_pto = valid & (outgoing != trial['before'] + trial['shift'])
  shift = base['shift'] != trial['shift']
  angle = abs(base['bus']-trial['bus']) > .05
  fields = {'preview': head, 'cmd': cmd_delta > 1e-6, 'cmd_exact': cmd_delta > 0.,
            'before': before, 'shift': shift, 'removed': before & shift & ~after_pto, 'after_pto': after_pto,
            'later_base': base['pto_valid'] & (abs(outgoing-10*base['bus']) > .5),
            'later_removed': after_pto & ~angle, 'later_introduced': valid & ~after_pto & angle,
            'introduced': ~before & shift & after_pto, 'valid_diff': trial['pto_valid'] != base['pto_valid']}
  regions = {'high': high, 'cruise_high': high & cruise, 'target': target, 'cruise_target': target & cruise, 'blink': blink, 'plan': plan,
             'lane': protected, 'driver': after(driver, 50), 'outside': ~high}
  result = {'ticks': len(idx), 'preview': int(head.sum()), 'changed': int(diff.sum()), 'messages': int(msg.sum())}
  for name, mask in regions.items():
    if name in ('cruise_high', 'cruise_target', 'lane', 'driver'):
      for key, changes in fields.items():
        result[name+'_'+key] = int((changes & mask).sum())
      result[name+'_base_shift'] = int(((base['shift'] != 0) & mask).sum())
      result[name+'_base_active'] = int((base['bus_on'] & mask).sum())
      result[name+'_max_cmd_delta_deg'] = float(np.max(cmd_delta[mask], initial=0.))
      result[name+'_peak_deg'] = float(np.max(abs(base['add'][mask]), initial=0.))
    result[name+'_ticks'] = int(mask.sum())
    result[name+'_changed'] = int((diff & mask).sum())
    result[name+'_jumps'] = int((jump & mask).sum())
  result['lane_messages'] = int((msg & protected).sum())
  return result


def compare(job):
  path, raw, modes = job
  models = samples(str(raw))
  with np.load(path) as data:
    start, end = validate_source(data, models[0])

    def play():
      rows, capture = pto_trace()
      out = chain.run(str(path), win=f'{start}:{end}', models=models, replay_can_valid=True, trace=capture)
      valid, before, offset = np.asarray(rows).T
      out.update(pto_valid=valid.astype(bool), before=before, shift=offset)
      return out

    _, cd, _ = chain.rc.load_e184().mk_controls()
    base = play()
    if not np.array_equal(base['idx'], np.arange(start, end)):
      raise ValueError('incomplete reference')
    rows = []
    for mode in modes:
      count = [0]
      with patch.object(cd.Controls, '_anticipate', method_for(cd, mode, count)):
        trial = play()
      row = audit(data, base, trial)
      rows.append({'segment': path.stem, 'mode': mode, 'used': count[0], **row})
    return rows


def main():
  p = argparse.ArgumentParser(description=__doc__)
  p.add_argument('output', type=Path)
  p.add_argument('archives', nargs='+', type=Path)
  p.add_argument('--logs', type=Path, action='append', required=True)
  p.add_argument('--modes', nargs='+', default=['follow', 'line'])
  p.add_argument('--workers', type=int, default=2)
  args = p.parse_args()
  if len(set(args.modes)) != len(args.modes) or len({a.stem for a in args.archives}) != len(args.archives):
    p.error('duplicate segment or mode')
  jobs = []
  for a in args.archives:
    raw = [d/(a.stem+'.zst') for d in args.logs]
    matches = {f.resolve() for f in raw if f.is_file()}
    if len(matches) != 1:
      p.error(f'{a.stem}: expected one matching log')
    jobs.append((a, matches.pop(), args.modes))
  with ProcessPoolExecutor(args.workers) as pool:
    write_results(args.output, [row for group in pool.map(compare, jobs) for row in group])


if __name__ == '__main__':
  main()
