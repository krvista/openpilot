"""Offline continuity audit of synchronized carState and packed sendcan samples."""
import argparse
import csv
import math


def audit(rows, start):
  """Start at the logged release marker. Stop before renewed effort, signalling or missing data."""
  first = sustained = previous = None
  run = drops = 0
  end = 'end'
  peak = 0.
  last = beginning = 0
  for row in rows:
    t, raw, press, flags, blink, active, gain = (float(row[k]) for k in
      ('log_s', 'torque_raw', 'pressed', 'handFlags', 'blink', 'active', 'gain'))
    if t < start:
      continue
    if not all(map(math.isfinite, (t, raw, press, flags, blink, active, gain))):
      raise ValueError('missing input')
    if t - start > 2:
      end = 'timeout'
      break
    if (previous is None and t - start > .05) or (previous is not None and not 0 < t - previous <= .05):
      end = 'gap'
      break
    if blink or press or int(flags) & 2 or abs(raw) >= 180:
      end = 'indicator' if blink else 'effort'
      break
    elapsed = round((t - start) * 1000)
    g = gain if active else 0.
    if g > 0 and first is None:
      first = elapsed
    if previous is not None:
      peak = max(peak, abs(g - last))
    if g >= .2:
      if not run:
        beginning = elapsed
      run += 1
      if run == 10 and sustained is None:
        sustained = beginning
    else:
      drops += int(run > 0)
      run = 0
    previous, last = t, g
  return dict(first_positive_ms=first, sustained_ms=sustained, drops_below_20=drops,
              peak_gain_step=round(peak, 3) if previous is not None else None, stop=end)


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('csv_file')
  parser.add_argument('segment')
  parser.add_argument('start', type=float)
  args = parser.parse_args()
  with open(args.csv_file) as f:
    print(audit((r for r in csv.DictReader(f) if r['segment'] == args.segment), args.start))
