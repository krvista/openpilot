"""Measure actual speed, set speed and timing coverage separately in high-speed cruise logs."""
import argparse
from pathlib import Path

import numpy as np

from tools.i6nv3_bench.phase247_replay import write_results
from tools.i6nv3_bench.phase286_delay import windows

BANDS = (115, 120, 125, 130)


def set_speeds(path, data):
  import zstandard
  from openpilot.cereal import log

  samples = []
  with path.open('rb') as f, zstandard.ZstdDecompressor().stream_reader(f) as reader:
    for i, e in enumerate(log.Event.read_multiple_bytes(reader.read())):
      if not i:
        start = e.logMonoTime * 1e-9
      if e.which() == 'carState':
        cs = e.carState
        samples.append((e.logMonoTime * 1e-9 - start, cs.vEgo * 3.6, cs.cruiseState.enabled, cs.gasPressed,
                        cs.brakePressed, cs.cruiseState.speed * 3.6))
  if len(samples) != len(data['T']):
    raise ValueError(f'{path.stem}: carState count mismatch')
  *trace, target = np.array(samples).T
  for column, key in zip(trace, ('T', 'v', 'cruise', 'gas', 'brake'), strict=True):
    if not np.allclose(column, data[key], atol=1e-6, rtol=0):
      raise ValueError(f'{path.stem}: {key} mismatch')
  return target


def coverage(data, name, target):
  t, speed = data['T'], data['v']
  if (not len(t) or t.ndim != 1 or not np.isfinite(t).all() or np.any(np.diff(t) <= 0)
      or any(x.shape != t.shape or not np.isfinite(x).all() for x in (speed, target))):
    raise ValueError(f'{name}: invalid timeline or speed')
  elapsed = np.diff(t, append=t[-1])
  elapsed[elapsed >= .035] = 0.
  enabled = data['cruise'] & data['lat'] & data['can_valid']
  pedals_off = ~data['gas'] & ~data['brake']
  lead = abs(data['cc_corner_add'])
  # Never infer the cruise target from vEgo.
  requested = np.rint(target).astype(int)
  rows, observations = [], []
  for lo in BANDS:
    hi = lo+5 if lo < 130 else np.inf
    band = enabled & (speed >= lo) & (speed < hi)
    if not band.any():
      continue
    if lo < 130:
      observations.extend(windows(data, name, speed_range=(lo, hi), cruise_only=True))
    for setting in np.unique(requested[band]):
      mask = band & (requested == setting)
      clear = mask & pedals_off
      quiet = clear & (abs(data['a_ego']) < .5)
      rows.append({'segment': name, 'lower_kph': lo, 'set_kph': int(setting), 'max_actual': float(speed[mask].max()),
                   'seconds': float(elapsed[mask].sum()), 'pedals_off_s': float(elapsed[clear].sum()),
                   'steady_s': float(elapsed[quiet].sum()), 'lead_s': float(elapsed[quiet & (lead > .01)].sum()),
                   'missing_lead_s': float(elapsed[quiet & ~np.isfinite(lead)].sum())})
  return rows, observations


def exposure(data, name, base, trial):
  idx = base['idx']
  if not np.array_equal(idx, trial['idx']):
    raise ValueError('unpaired speed samples')
  on = (data['v'][idx] >= BANDS[0]) & data['cruise'][idx] & data['lat'][idx] & data['can_valid'][idx]
  if not on.any() or not all(np.isfinite(r[k]).all() for r in (base, trial) for k in ('bus', 'add', 'gain', 'bus_on')):
    raise ValueError('missing cruise outputs')
  different = ((abs(base['bus']-trial['bus']) > .05) | (abs(base['gain']-trial['gain']) > 1e-6)
               | (base['bus_on'] != trial['bus_on']))
  lead = abs(base['add']-trial['add']) > 1e-7
  other = data['v'][idx[different & ~on]]
  return {'segment': name, 'ticks': int(on.sum()), 'preview_changed': int((lead & on).sum()),
          'wire_changed': int((different & on).sum()), 'base_peak_deg': float(np.max(abs(base['add'][on]))),
          'other_changes': len(other), 'other_min_kph': float(other.min()) if len(other) else None,
          'other_max_kph': float(other.max()) if len(other) else None}


def main():
  p = argparse.ArgumentParser(description=__doc__)
  p.add_argument('prefix')
  p.add_argument('archives', type=Path, nargs='+')
  p.add_argument('--logs', type=Path, action='append', required=True, help='Matching raw single-segment rlogs, repeat for multiple folders')
  p.add_argument('--replay', action='store_true', help='Compare the distance trial with 0.5 s rearming against the reference')
  args = p.parse_args()
  if len({a.stem for a in args.archives}) != len(args.archives):
    p.error('duplicate segment')
  rows, observations, comparisons = [], [], []
  for archive in sorted(args.archives):
    with np.load(archive) as d:
      if not np.any((d['v'] >= BANDS[0]) & d['cruise'] & d['lat'] & d['can_valid']):
        continue
      files = [folder / (archive.stem+'.zst') for folder in args.logs]
      matches = {f.resolve() for f in files if f.is_file()}
      if len(matches) != 1:
        p.error(f'{archive.stem}: expected one matching raw log')
      log_path = matches.pop()
      r, w = coverage(d, archive.stem, set_speeds(log_path, d))
      rows.extend(r)
      observations.extend(w)
      if args.replay:
        from tools.i6nv3_bench.phase288_replay import paired_replay
        from tools.i6nv3_bench.phase292_cruise import CruisePreview
        base, trial, _ = paired_replay(archive, log_path, d, 'retime', CruisePreview(distance=True, rearm_ticks=50))
        comparisons.append(exposure(d, archive.stem, base, trial))
  write_results(Path(args.prefix+'-coverage.csv'), rows)
  write_results(Path(args.prefix+'-windows.csv'), observations)
  if args.replay:
    write_results(Path(args.prefix+'-replay.csv'), comparisons)
  print(f'{len(args.archives)} segments, {len({r["segment"] for r in rows})} in range, {len(observations)} usable windows')
  for lo in BANDS:
    batch = [r for r in rows if r['lower_kph'] == lo]
    print(lo, {key: round(sum(r[key] for r in batch), 3) for key in ('seconds', 'pedals_off_s', 'steady_s', 'lead_s', 'missing_lead_s')})


if __name__ == '__main__':
  main()
