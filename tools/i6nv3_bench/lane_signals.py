"""Offline modelV2 checks on raw rlogs. Each model event counts once, before control-rate resampling.

  PYTHONPATH=.:opendbc_repo python -m tools.i6nv3_bench.lane_signals rlog.zst ...

Check the two inner lines only. An incomplete pair counts once as missing.
For complete pairs the probability checks include invalid events, whose valid
flags are tallied separately. A finite positive
legacy minimum despite a malformed input can leave a lane term eligible. This
does not prove that controlsd used the frame or that a command was sent.
"""
import argparse
import json
import math
import warnings
from pathlib import Path


def audit(events):
  counts = dict(model_frames=0, invalid_event=0, missing_inner=0, nonfinite_left=0, nonfinite_right=0,
                out_of_range=0, finite_positive_min_on_bad_pair=0, longest_bad_run=0)
  run, first = 0, None
  for event in events:
    if event.which() != 'modelV2':
      continue
    counts['model_frames'] += 1
    counts['invalid_event'] += int(not event.valid)
    probs = event.modelV2.laneLineProbs
    bad = len(probs) < 3
    if bad:
      counts['missing_inner'] += 1
    else:
      left, right = float(probs[1]), float(probs[2])
      pair = (left, right)
      finite = math.isfinite(left) and math.isfinite(right)
      outside = any(math.isfinite(v) and not 0 <= v <= 1 for v in pair)
      counts['nonfinite_left'] += int(not math.isfinite(left))
      counts['nonfinite_right'] += int(not math.isfinite(right))
      counts['out_of_range'] += int(outside)
      bad = not finite or outside
      if bad:
        minimum = min(left, right)
        counts['finite_positive_min_on_bad_pair'] += int(math.isfinite(minimum) and minimum > 0)
    if bad and first is None:
      first = int(event.logMonoTime)
    run = run + 1 if bad else 0
    counts['longest_bad_run'] = max(counts['longest_bad_run'], run)
  return dict(counts, first_bad_mono_ns=first)


def audit_file(path):
  from openpilot.tools.lib.logreader import LogReader
  if not path.is_file():
    raise FileNotFoundError(path)
  # LogReader can return a readable prefix on a damaged event. Never count that
  # prefix as a complete, clean segment.
  with warnings.catch_warnings():
    warnings.filterwarnings('error', message='Corrupted events detected', category=RuntimeWarning)
    try:
      return audit(LogReader(str(path.resolve())))
    except RuntimeWarning as exc:
      raise ValueError(f'{path}: {exc}') from exc


def main():
  parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  parser.add_argument('logs', nargs='+', type=Path)
  for path in parser.parse_args().logs:
    print(json.dumps(dict(segment=path.name, **audit_file(path)), allow_nan=False), flush=True)


if __name__ == '__main__':
  main()
