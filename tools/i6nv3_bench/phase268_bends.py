"""Offline sensitivity study for Phase 264. Requires the phase test harness."""
import argparse
from itertools import product
from pathlib import Path
from unittest.mock import patch

import numpy as np

from phase_tests.test_phase264 import P, falling, loop
from tools.i6nv3_bench.phase247_replay import write_results

VARIANTS = {'base': {}, 'early': {'LETGO_LIFT_LEAD_DPS': 6.}, 'short': {'LETGO_LIFT_LEAD_FADE': .90},
            'long': {'LETGO_LIFT_LEAD_FADE': .975}}


def request(profile, req):
  if profile == 'hold':
    return lambda k: req
  if profile == 'exit':
    return falling(req, .5, 60, 20)
  if profile == 'stair':
    fall = falling(req, .7, 70, 10)
    return lambda k: fall(5*(k//5))
  if profile == 'resume':
    return lambda k: req * (1.-.22*max(0., 1.-abs(k-50)/35))
  raise ValueError(profile)


def measure(trace):
  wheel, target, proxy, gain, lift = trace
  if not all(np.isfinite(x).all() for x in trace[:4]):
    raise ValueError('invalid trajectory')
  err = (wheel-target)*np.sign(target[0])
  return {'lift_ms': 10*lift if lift is not None else None, 'gap_500_deg': abs(err[50]),
          'rms_deg': np.sqrt(np.mean(err**2)), 'outside_deg': max(0., err[25:].max()),
          'inside_deg': max(0., -err[25:].min()), 'late_rms_deg': np.sqrt(np.mean(err[100:]**2)),
          'peak_proxy': abs(proxy).max(), 'step_proxy': abs(np.diff(proxy)).max()}


def run(speed, stops, sign, profile, event):
  req = sign * 30.
  # The measured hand reappears 350 ms after release, while the exit lead may still be active.
  kw = {}
  if event == 'driver':
    kw['tq_after'] = lambda k: -sign * (0 if k < 35 else 180 if k < 40 else 430)
  elif event == 'blinker':
    kw['blinker' if sign > 0 else 'blinker_right'] = lambda k: k >= 35
  elif event != 'clear':
    raise ValueError(event)
  rows = []
  for mode, params in VARIANTS.items():
    with patch.multiple(P, LETGO_LIFT=True, **params):
      trace = loop(True, speed, req, sign*33., stops, n=175, req_after=request(profile, req), **kw)
    if mode == 'base':
      base = trace
    changed = (abs(trace[2]-base[2]) > 1e-6) | (abs(trace[3]-base[3]) > 1e-6)
    up = abs(trace[2]) > abs(base[2])+1e-6
    rows.append({'kph': speed, 'stops': stops, 'sign': sign, 'profile': profile, 'event': event, 'mode': mode,
                 'changed': changed.sum(), 'before': changed[:35].sum(), 'after': changed[35:].sum(),
                 'after_up': up[35:].sum(), **measure(trace)})
  return rows


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('output', type=Path)
  args = parser.parse_args()
  cases = product((18., 27., 38., 52.), (False, True), (-1, 1), ('hold', 'exit', 'stair', 'resume'), ('clear', 'driver', 'blinker'))
  write_results(args.output, [row for case in cases for row in run(*case)])
