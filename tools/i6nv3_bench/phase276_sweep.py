"""Branch from every altered low-speed output with a common wheel trajectory. Offline Sim only."""
import argparse
from copy import deepcopy
from itertools import product
from pathlib import Path

import numpy as np

from phase_tests.test_phase264 import drive, loop
from tools.i6nv3_bench.phase247_replay import write_results
from tools.i6nv3_bench.phase268_bends import measure, request
from tools.i6nv3_bench.phase269_residual import LOW, OPTIONS, angles, setting

EVENTS = ('positive', 'negative', 'press_left', 'press_right', 'left', 'right', 'plan_left', 'plan_right')
HORIZON = 50
SCORE = 175


def interrupt(event, j, pulse=False):
  if event == 'clear':
    return {}
  if pulse and j >= (1 if event in ('positive', 'negative') else 10):
    return {}
  if event in ('positive', 'negative'):
    return {'tq': (1 if event == 'positive' else -1) * (180. if j < 5 else 430.)}
  if event in ('press_left', 'press_right'):
    return {'tq': 430. if event == 'press_left' else -430., 'pressed': True}
  if event in ('left', 'right'):
    return {'blinker' if event == 'left' else 'blinker_right': True}
  if event in ('plan_left', 'plan_right'):
    return {'cc_lc_active': True, 'cc_blinker_left' if event == 'plan_left' else 'cc_blinker_right': True}
  raise ValueError(event)


def output(sim):
  return sim.tx_angle(), sim.tx_gain() if sim.effective_lat_active() else 0., int(sim.effective_lat_active())


def branch(snapshot, start, speed, wheel, req, event, pulse):
  # Vehicle parameters are constant during each case. Keep them shared like the controller's
  # existing shadow branch, without repeatedly serializing the same Cap'n Proto builders.
  sim = deepcopy(snapshot, {id(x): x for x in (snapshot.cc.CP, snapshot.cc.CP_SP)})
  result = [output(sim)]
  for j in range(HORIZON):
    k = start+j
    sim.step(v=speed/3.6, cmd=req(k), wheel=wheel[k], mdps_angle_2=wheel[k], lead_dist=15., **interrupt(event, j, pulse))
    result.append(output(sim))
  return np.asarray(result)


def changes(x, y):
  return np.any(abs(x-y) > 1e-6, axis=1)


def assess(a, b, wheel):
  if a.shape != (HORIZON+1, 3) or b.shape != a.shape or wheel.shape != (HORIZON+1,):
    raise ValueError('truncated handover')
  if not all(np.isfinite(x).all() for x in (a, b, wheel)):
    raise ValueError('invalid handover')
  changed = changes(a, b)
  if not changed[0]:
    raise ValueError('not exposed')
  def effort(x):
    return (x[:, 0]-wheel)*x[:, 1]*x[:, 2]
  fa, fb = effort(a), effort(b)
  steps = abs(b[1]-b[0])-abs(a[1]-a[0])
  return {'first': int(changed[1]), 'after': int(changed[1:].sum()),
          'up': int((abs(fb[1:]) > abs(fa[1:])+1e-6).sum()),
          'gain_up': int((b[1:, 1] > a[1:, 1]+1e-6).sum()), 'active_up': int((b[1:, 2] > a[1:, 2]).sum()),
          'angle_step': round(float(steps[0]), 6), 'gain_step': round(float(steps[1]), 6),
          'effort_step': round(float(abs(fb[1]-fb[0])-abs(fa[1]-fa[0])), 6)}


def forks(mode, v, demand, held, wheel, req, ref=None, sites=None, pulse=False):
  history, results = [], {}

  def collect(k, sim):
    if k < 0:
      return
    y = output(sim)
    history.append(y)
    if k >= SCORE or (ref is not None and np.allclose(y, ref[k], rtol=0, atol=1e-6)) or (sites is not None and k not in sites):
      return
    for event in ('clear', *EVENTS):
      results[k, event] = branch(sim, k+1, v, wheel, req, event, pulse)

  with setting(mode):
    drive(True, v, demand, held, n=len(wheel), wheel=lambda k: wheel[k], req_after=req, lead_dist=15., cb=collect)
  history = np.asarray(history)
  for (k, event), trace in results.items():
    if event == 'clear' and not np.array_equal(history[k:k+HORIZON+1], trace):
      raise ValueError('fork did not reproduce no-intervention history')
  return history, results


def path(profile, demand):
  if profile in ('early', 'gradual', 'late'):
    pivot, half, depth = {'early': (32, 20, .16), 'gradual': (45, 35, .15), 'late': (75, 35, .22)}[profile]
    return lambda k: demand * (1.-depth*max(0., 1.-abs(k-pivot)/half))
  if profile in ('sampled', 'reversal', 'brief', 'sample_exit', 'correction'):
    continuous = request('resume', demand)
    if profile in ('sampled', 'sample_exit', 'correction'):
      pivot = {'sampled': None, 'sample_exit': 60, 'correction': 58}[profile]
      def sampled(k):
        if pivot is None or k < pivot:
          return continuous(5*(k//5))
        return continuous(55)*max(.55, 1.-(k-pivot+1)*.01)
      return sampled
    pivot = 54 if profile == 'brief' else 56
    return lambda k: continuous(k) if k <= pivot else continuous(pivot)*max(.55, 1.-(k-pivot)*.01)
  return request(profile, demand)


def run(v, demand, held, stops, profile, modes, pulse=False):
  req = path(profile, demand)
  common = {'kph': v, 'demand': demand, 'held': held, 'stops': stops, 'profile': profile, 'pulse': pulse}
  tests, paths, trials, sites = [], [], {}, set()
  for mode in ('base', *modes):
    with setting(mode):
      trace = loop(True, v, demand, held, stops, n=SCORE+HORIZON, req_after=req)
    stats = measure([x[:SCORE] for x in trace[:4]]+[trace[4]])
    paths.append({**common, 'mode': mode, **stats})
    if mode == 'base':
      wheel = trace[0]
      ref, _ = forks('base', v, demand, held, wheel, req, sites=set())
      if not np.array_equal(ref[:, 1], trace[3]):
        raise ValueError('fixed and moving reference gains differ')
      continue
    _, trial = forks(mode, v, demand, held, wheel, req, ref=ref, pulse=pulse)
    trials[mode] = trial
    sites.update(k for k, _ in trial)
  if sites:
    _, base = forks('base', v, demand, held, wheel, req, sites=sites, pulse=pulse)
    for mode, trial in trials.items():
      for (k, event), b in trial.items():
        if event != 'clear':
          score = assess(base[k, event], b, wheel[k:k+HORIZON+1])
          tests.append({**common, 'mode': mode, 'index': k+1, 'event': event, **score})
  return paths, tests


def cases(holdout, timing=False):
  grid = ([(16., 22., 24.), (21., 41., 42.), (24., 48., 50.), (29., 44., 54.), (32., 19., 41.), (45., 25., 43.)]
          if holdout else [(v, *angles(v, 1)) for v in (18., 27., 38., 52.)])
  profiles = ('early', 'gradual', 'late') if timing else ('hold', 'exit', 'stair', 'resume')
  for (v, demand, held), sign, stops, profile in product(grid, (-1, 1), (False, True), profiles):
    yield v, sign*demand, sign*held, stops, profile


if __name__ == '__main__':
  p = argparse.ArgumentParser(description=__doc__)
  p.add_argument('prefix')
  p.add_argument('--modes', nargs='+', choices=(*LOW, *OPTIONS), required=True)
  p.add_argument('--holdout', action='store_true')
  p.add_argument('--timing', action='store_true')
  p.add_argument('--pulse', action='store_true')
  p.add_argument('--reversal', action='store_true', help='vary a second change of demand during a return')
  p.add_argument('--recheck', action='store_true', help='also reverse a sample-held request just after correction')
  args = p.parse_args()
  paths, tests = [], []
  jobs = cases(args.holdout, args.timing)
  if args.reversal or args.recheck:
    if args.timing or args.holdout:
      p.error('the reversal grid uses its own profiles and speeds')
    profiles = ('resume', 'sampled', 'brief', 'reversal')
    if args.recheck:
      profiles += ('sample_exit', 'correction')
    jobs = ((v, sign*d, sign*h, stops, profile)
            for (v, d, h), sign, stops, profile in product([(18., 30., 33.), (21., 41., 42.), (24., 48., 50.)],
                                                           (-1, 1), (False, True), profiles))
  for case in jobs:
    a, b = run(*case, args.modes, pulse=args.pulse)
    paths.extend(a)
    tests.extend(b)
    print(*case, len(b), flush=True)
  write_results(Path(args.prefix+'-paths.csv'), paths)
  write_results(Path(args.prefix+'-tests.csv'), tests)
  if not tests:
    raise SystemExit('no changed outputs to challenge')
