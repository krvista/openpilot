"""Time-based audit of recorded low-speed steering releases and an optional aligned replay.

Uses real step timestamps. Never use the recorded wheel as a simulated response to a replay.
"""
import argparse
from collections import Counter
from pathlib import Path

import numpy as np

from tools.i6nv3_bench.phase247_replay import write_results
from tools.i6nv3_bench.phase264_letgo import COLS, LATCHED


def response(t, active, gain, bus, wheel, command):
  """Step values held to the next sample. The final sample closes the interval."""
  active = active & (gain > 0.)
  above = active & (gain >= .2)
  # A gain cap can lower the gain while the angle error grows. Check the product separately.
  toward = active & (gain * (bus-wheel) * np.sign(command-wheel) >= 1.)

  def delay(ids):
    return round(1000*(t[ids[0]]-t[0])) if len(ids) else None

  def continuous(mask):
    edges = np.flatnonzero(np.diff(np.r_[False, mask, False].astype(int)))
    starts, ends = edges[::2], np.minimum(edges[1::2], len(t)-1)
    return delay(starts[t[ends]-t[starts] >= .100-1e-9])

  return {'first_ms': delay(np.flatnonzero(active)), 'steady_ms': continuous(above),
          'drops': int((above[:-1] & ~above[1:]).sum()), 'above_ms': round(1000*np.diff(t)[above[:-1]].sum()),
          'toward_ms': continuous(toward), 'toward_total_ms': round(1000*np.diff(t)[toward[:-1]].sum())}


def events(data, replay=None, *, reinput=False):
  keys = COLS + ['can_valid', 'lat', 'pressed', 'lb', 'rb']
  x = {k: np.asarray(data[k]) for k in keys}
  t, w, req = x['T'], x['ang'], x['cc_used']
  if any(a.shape != (len(t),) for a in x.values()) or not np.isfinite(t).all() or np.any(np.diff(t) <= 0):
    raise ValueError('invalid release timeline')
  valid = np.logical_and.reduce([np.isfinite(a) for a in x.values()])
  valid &= x['can_valid'].astype(bool) & (x['tx_step_active'] >= 0)
  # The two delayed flags on the carState grid describe the step two samples earlier.
  hand = x['hand_flags'][2:]
  reason = x['lat_reason'][2:]
  pressed = x['pressed'][:-2].astype(bool) | ((np.where(np.isfinite(hand), hand, 0).astype(int) & 2) != 0)
  busy = pressed | (abs(x['tq_s'][:-2]) >= 180)
  lane = x['lb'].astype(bool) | x['rb'].astype(bool) | (x['lcs'] > 0)
  out, skip = [], Counter()
  if replay is not None:
    replay = {k: replay[k] for k in ('idx', 'bus_on', 'gain', 'bus', 'cmd')}
    idx = replay['idx']
    if (idx.ndim != 1 or idx.dtype.kind not in 'iu' or not len(idx) or idx[0] < 0 or idx[-1] >= len(t) or np.any(np.diff(idx) != 1)
        or any(y.shape != idx.shape or not np.isfinite(y).all() for y in replay.values())):
      raise ValueError('invalid replay grid')
  for i in np.flatnonzero(busy[:-1] & ~busy[1:])+1:
    if i < 5 or pressed[max(0, i-20):i].sum() < 5 or not 15 <= x['v'][i] < 60 or abs(w[i]) < 8:
      continue
    j = t.searchsorted(t[i]+.5-1e-9)
    if j >= len(busy) or t[i]-t[0] < .25 or t[-1]-t[j] < .25:
      skip['boundary'] += 1
      continue
    win = slice(i, j+1)
    around = slice(t.searchsorted(t[i]-.25, side='right')-1, t.searchsorted(t[j]+.25)+1)
    if (not valid[max(i-20, 0):j+1].all() or not np.isfinite(hand[win]).all() or not np.isfinite(reason[win]).all()
        or np.any(np.diff(t[around]) > .05) or any(not np.isfinite(x[k][around]).all() for k in ('lb', 'rb', 'lcs'))):
      skip['data'] += 1
      continue
    returned = None
    if reinput:
      # A separate cohort. Let a sustained effort end observation BEFORE that input.
      hits = np.flatnonzero(busy[win])
      if not len(hits):
        skip['no_return'] += 1
        continue
      k = i+hits[0]
      end = t.searchsorted(t[k]+.05-1e-9)
      if (end >= len(busy) or not .100-1e-9 <= t[k]-t[i] <= .500+1e-9 or not busy[k:end].all()
          or not valid[k:end+1].all() or not np.isfinite(hand[k:end+1]).all()):
        skip['short_or_unconfirmed'] += 1
        continue
      returned = round(1000*(t[k]-t[i]))
      j = k-1
      win = slice(i, j+1)
    if busy[win].any() or not x['lat'][win].all() or lane[around].any():
      skip['interrupted'] += 1
      continue
    if min(req[i]/w[i], req[j]/w[i]) < .6:
      skip['unwind'] += 1
      continue
    d = t[win]
    paused = np.isin(reason[i:j], LATCHED)
    row = {'sec': round(t[i]-t[0], 3), 'kph': round(x['v'][i], 2), 'wheel_deg': round(w[i], 2),
           'elapsed_ms': round(1000*(t[j]-t[i])), 'latched_ms': round(1000*np.diff(d)[paused].sum()),
           'parking_ms': round(1000*np.diff(d)[reason[i:j] == 4].sum()), 'reinput_ms': returned,
           'kept': round(w[j]/w[i], 4), 'gap_deg': round(abs(w[j]-req[j]), 3)}
    row.update(response(d, x['tx_step_active'][win] == 2, x['tx_step_gain'][win], x['tx_step_angle'][win], w[win], req[win]))
    if replay is not None:
      if idx[0] > i or idx[-1] < j:
        skip['coverage'] += 1
        continue
      part = slice(i-idx[0], j+1-idx[0])
      stats = response(d, replay['bus_on'][part], replay['gain'][part], replay['bus'][part], w[win], replay['cmd'][part])
      row.update({'replay_'+k: v for k, v in stats.items()})
    out.append(row)
  return out, skip


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('output', type=Path)
  parser.add_argument('archives', nargs='+', type=Path)
  parser.add_argument('--replay', type=Path)
  parser.add_argument('--reinput', action='store_true', help='only releases interrupted by renewed effort within 100–500 ms')
  args = parser.parse_args()
  rows, counts = [], Counter()
  for archive in args.archives:
    with np.load(archive) as source:
      if args.replay:
        with np.load(args.replay / archive.name) as other:
          batch, rejected = events(source, other, reinput=args.reinput)
      else:
        batch, rejected = events(source, reinput=args.reinput)
    rows.extend(dict(segment=archive.stem, **row) for row in batch)
    counts.update(rejected)
  write_results(args.output, rows)
  print(len(rows), 'scored, excluded', dict(counts))
