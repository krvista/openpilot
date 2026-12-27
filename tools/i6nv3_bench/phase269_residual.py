"""Look for residual steering on identical wheel inputs, interrupting a changed output."""
import argparse
from contextlib import contextmanager
from itertools import product
from pathlib import Path
from unittest.mock import patch

import numpy as np

from phase_tests.test_phase264 import P, ccmod, drive, loop
from tools.i6nv3_bench.phase247_replay import write_results
from tools.i6nv3_bench.phase268_bends import VARIANTS, measure, request
from tools.i6nv3_bench.phase273_relief import LOW, study
from tools.i6nv3_bench.phase275_unwind import OPTIONS, unwind_trial

EVENTS = ('positive', 'negative', 'left', 'right')


def closing(history, req, wheel):
  """Net bend demand growth over eight ticks. Reject steps crossing straight."""
  if req is None or len(history) < 8 or not np.isfinite([req, wheel, history[-8]]).all():
    return False
  return wheel*history[-8] > 0 and np.sign(wheel)*(req-history[-8]) > .8


def local_lead(previous, nominal, limit):
  # Never take the lead through zero or accelerate an unwind that is already rate limited.
  return nominal - min(.25, .20*nominal, max(nominal-previous+limit, 0.))


@contextmanager
def setting(mode):
  if mode in OPTIONS:
    with unwind_trial(mode):
      yield
    return
  if mode in LOW:
    # The Sim harness only supplies angle, effort and driver flags. No CAN validity input.
    with study(mode, synthetic=True):
      yield
    return
  if mode not in ('retighten', 'gentle', 'local'):
    with patch.multiple(P, LETGO_LIFT=True, **VARIANTS[mode]):
      yield
    return
  original = ccmod.CarController._letgo_lift

  def trial(self, cc, clean, grip, tqa, turn, kph, req, wheel, scen_ok):
    previous = self.lgl_lead
    if mode == 'local':
      # Keep the unmodified lead history for the original method. No other state is restored.
      self.lgl_lead = getattr(self, '_bench_lead', previous)
    growing = (self.lgl_go and self.lgl_did and clean and not grip and tqa < P.LETGO_LIFT_NM and not turn
               and not (cc.leftBlinker or cc.rightBlinker or self.lc_on) and closing(self.lgl_req, req, wheel))
    behind = growing and abs(req) > abs(wheel) + .5
    if mode == 'retighten' and growing:
      self.lgl_fall *= .80 / P.LETGO_LIFT_LEAD_FADE
    elif mode == 'gentle' and behind and previous >= 1.:
      self.lgl_fall *= .925 / P.LETGO_LIFT_LEAD_FADE
    result = original(self, cc, clean, grip, tqa, turn, kph, req, wheel, scen_ok)
    if mode == 'local':
      self._bench_lead = self.lgl_lead
      if behind and self.lgl_go:
        self.lgl_lead = local_lead(previous, self.lgl_lead, P.LETGO_LIFT_LEAD_STEP)
    return result

  with patch.object(ccmod.CarController, '_letgo_lift', trial), patch.object(P, 'LETGO_LIFT', True):
    yield


def angles(speed, sign):
  # Low-speed grip and angle-passive latches need different wheel positions.
  demand, held = {18.: (30., 33.), 27.: (45., 49.), 38.: (45., 49.), 52.: (50., 54.)}[speed]
  return sign*demand, sign*held


def fixed(speed, sign, req, wheel, mode, event=None, index=None):
  kw = {}
  if event in ('positive', 'negative'):
    kw['tq_after'] = lambda k: (1 if event == 'positive' else -1) * (0 if k < index else 180 if k < index+5 else 430)
  elif event in ('left', 'right'):
    kw['blinker' if event == 'left' else 'blinker_right'] = lambda k: k >= index
  elif event is not None:
    raise ValueError(event)
  with setting(mode):
    rows = drive(True, speed, *angles(speed, sign), n=len(wheel), wheel=lambda k: wheel[k], req_after=req, lead_dist=15., **kw)
  a = np.array([(r['bus'], r['gain'], r['act']) for r in rows if r['k'] >= 0]).T
  if not np.isfinite(a).all() or a.shape != (3, len(wheel)):
    raise ValueError('invalid trace')
  return a


def delta(a, b, wheel):
  change = (abs(a[0]-b[0]) > .05) | (abs(a[1]-b[1]) > 1e-6) | (a[2] != b[2])
  return change, abs(b[0]-wheel)*b[1] - abs(a[0]-wheel)*a[1]


def challenge(a, b, wheel):
  """Place the interruption one sample after the largest exposed change, with 500 ms left."""
  changed, force = delta(a, b, wheel)
  sites = np.flatnonzero(changed[:-50])
  if not len(sites):
    return None
  return int(sites[np.argmax(abs(force[sites]))])+1


def compare(a, b, wheel, i):
  changed, force = delta(a, b, wheel)
  if not changed[i-1]:
    raise ValueError('no change before interrupt')
  end = i+50
  return {'first': int(changed[i]), 'after': int(changed[i:end].sum()), 'up': int((force[i:end] > 1e-6).sum()),
          'gain_up': int((b[1, i:end] > a[1, i:end]+1e-6).sum()), 'active_up': int((b[2, i:end] > a[2, i:end]).sum()),
          'step_deg': round(abs(b[0, i]-b[0, i-1])-abs(a[0, i]-a[0, i-1]), 4),
          'step_gain': round(abs(b[1, i]-b[1, i-1])-abs(a[1, i]-a[1, i-1]), 5)}


def run(speed, stops, sign, profile, modes):
  req = request(profile, angles(speed, sign)[0])
  rows = []
  for mode in ('base', *modes):
    with setting(mode):
      trace = loop(True, speed, *angles(speed, sign), stops, n=175, req_after=req)
    if mode == 'base':
      wheel = trace[0]
      base = fixed(speed, sign, req, wheel, mode)
    other = base if mode == 'base' else fixed(speed, sign, req, wheel, mode)
    i = challenge(base, other, wheel)
    info = {'kph': speed, 'stops': stops, 'sign': sign, 'profile': profile, 'mode': mode, 'index': i}
    rows.append(dict(**info, event='clear', **measure(trace)))
    if i is None:
      continue
    for event in EVENTS:
      a, b = (fixed(speed, sign, req, wheel, name, event, i) for name in ('base', mode))
      if not np.array_equal(a[:, :i], base[:, :i]) or not np.array_equal(b[:, :i], other[:, :i]):
        raise ValueError('input changed before interrupt')
      rows.append(dict(**info, event=event, **compare(a, b, wheel, i)))
  return rows


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('output', type=Path)
  parser.add_argument('--modes', nargs='+', choices=('short', 'early', 'long', 'retighten', 'gentle', 'local', *LOW, *OPTIONS), default=['retighten'])
  args = parser.parse_args()
  cases = product((18., 27., 38., 52.), (False, True), (-1, 1), ('hold', 'exit', 'stair', 'resume'))
  results = [r for case in cases for r in run(*case, args.modes)]
  fields = dict.fromkeys(k for row in results for k in row)
  write_results(args.output, [fields | row for row in results])
