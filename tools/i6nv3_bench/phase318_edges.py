"""Audit model output coverage only. Predicted road edges do not label physical curbs."""
import argparse
from pathlib import Path

import numpy as np

from tools.i6nv3_bench.phase247_replay import samples, write_results


def audit(archive, rlog):
  if archive.stem != rlog.stem:
    raise ValueError('unpaired names')
  t, models = samples(str(rlog))
  with np.load(archive) as data:
    recorded = data['model_t20']
    if t.shape != recorded.shape or not np.allclose(t, recorded, atol=1e-6, rtol=0):
      raise ValueError('unpaired timestamps')
  valid, confident, inverted = 0, 0, 0
  for m in models:
    if (len(m.laneLines), len(m.laneLineProbs), len(m.roadEdges), len(m.roadEdgeStds)) != (4, 4, 2, 2):
      continue
    curves = (m.roadEdges[0], m.laneLines[1], m.laneLines[2], m.roadEdges[1])
    if any(not len(c.x) or not len(c.y) or c.x[0] != 0 for c in curves):
      continue
    y = [c.y[0] for c in curves]
    probs = list(m.laneLineProbs)[1:3]
    stds = list(m.roadEdgeStds)
    if (not np.isfinite([*y, *probs, *stds]).all() or min(probs) < 0 or max(probs) > 1 or min(stds) < 0):
      continue
    valid += 1
    confident += min(probs) >= .9
    inverted += y[0] >= y[1] or y[2] >= y[3] or y[1] >= y[2]
  return {'segment': archive.stem, 'models': len(models), 'geometry_at_x0': valid, 'both_probs_ge_090': confident,
          'unordered_at_x0': inverted, 'curb_evidence': 'unknown'}


if __name__ == '__main__':
  p = argparse.ArgumentParser(description=__doc__)
  p.add_argument('output', type=Path)
  p.add_argument('--pair', nargs=2, metavar=('NPZ', 'ZST'), type=Path, action='append', required=True)
  args = p.parse_args()
  if len({a.stem for a, _ in args.pair}) != len(args.pair):
    p.error('duplicate segment')
  write_results(args.output, [audit(*pair) for pair in args.pair])
