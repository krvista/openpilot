"""Offline handover diagnostics in LKAS_ALT angle and gain counts. Never used in control."""
import argparse
import csv
import math
from collections import defaultdict
from pathlib import Path

from tools.i6nv3_bench.phase247_replay import write_results

EVENTS = ('left', 'right', 'positive', 'negative')
UNITS = {'bus': .1, 'gain': .004}


def counts(value, unit):
  scaled = float(value) / unit
  if not math.isfinite(scaled) or abs(scaled - round(scaled)) > .001:
    raise ValueError('not on the message grid')
  return round(scaled)


def edge(a, b, i):
  """d is the actual pre-interrupt offset. s is the reference step, r the residual."""
  if not 0 < i < len(a['idx']) or len(b['idx']) != len(a['idx']):
    raise ValueError('invalid interrupt index')
  stats = {}
  for k, unit in UNITS.items():
    old, new = (counts(v, unit) for v in a[k][i-1:i+1])
    other, now = (counts(v, unit) for v in b[k][i-1:i+1])
    stats.update({k+'_d': other-old, k+'_s': new-old, k+'_r': now-new})
  return stats


def intersection(steps):
  """All d satisfying |s-d| <= |s| on every branch if the first packet equals stock."""
  if not steps:
    raise ValueError('no reference steps')
  return max(min(0, 2*s) for s in steps), min(max(0, 2*s) for s in steps)


def summarize(rows):
  groups = defaultdict(dict)
  for row in rows:
    key = row['segment'], int(row['index']), row['candidate'], row.get('pattern', 'sustained')
    event = row['event']
    if event in groups[key]:
      raise ValueError('duplicate event')
    groups[key][event] = row
  out = []
  for (name, i, candidate, pattern), group in groups.items():
    if set(group) != {'control', *EVENTS}:
      raise ValueError('incomplete branch set')
    result = {'segment': name, 'index': i, 'candidate': candidate, 'pattern': pattern}
    for k in UNITS:
      offsets = {int(x[k+'_d']) for x in group.values()}
      if len(offsets) != 1:
        raise ValueError('history changed before injection')
      d, = offsets
      steps = [int(group[e][k+'_s']) for e in EVENTS]
      lo, hi = intersection(steps)
      result.update({k+'_d': d, k+'_lo': lo, k+'_hi': hi, k+'_outside': int(not lo <= d <= hi),
                     k+'_jump_if_equal': sum(abs(s-d) > abs(s) for s in steps),
                     k+'_jump_actual': sum(abs(int(group[e][k+'_r'])+s-d) > abs(s) for e, s in zip(EVENTS, steps, strict=True))})
    result['exposed'] = int(any(result[k+'_d'] for k in UNITS))
    out.append(result)
  if not out:
    raise ValueError('empty set')
  return out


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('input', type=Path)
  parser.add_argument('output', type=Path)
  args = parser.parse_args()
  with args.input.open(newline='') as src:
    write_results(args.output, summarize(csv.DictReader(src)))
