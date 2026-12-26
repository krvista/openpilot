"""Reproduce Phase 266 method timings using a trusted 2fe7026 tree. No road timing guarantees."""
import argparse
import importlib.util
import math
import sys
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

from opendbc.car.hyundai import carcontroller as cc
from phase_tests.harness import Sim
from phase_tests.test_control_compute import cd, mk_model

ROOT = Path(__file__).resolve().parents[2]


def prior(tree, module):
  source = tree / Path(module.__file__).resolve().relative_to(ROOT)
  spec = importlib.util.spec_from_file_location(module.__name__ + '_prior', source)
  old = importlib.util.module_from_spec(spec)
  sys.modules[spec.name] = old
  spec.loader.exec_module(old)
  return old


def report(name, values):
  x = np.array(values[2:])  # discard two warm-up blocks
  change = 100*(x[:, 1]/x[:, 0]-1)
  print(name, 'us', *np.round(np.median(x, axis=0), 3), 'paired median %', round(float(np.median(change)), 2),
        'wins', (change < 0).sum(), '/', len(change), flush=True)


def bench(name, pair, samples, blocks):
  if pair[0]() != pair[1]():
    raise ValueError(name)
  times = []
  for j in range(blocks+2):
    row = [0., 0.]
    for k in ((0, 1) if j % 2 == 0 else (1, 0)):
      f = pair[k]
      start = time.thread_time_ns()
      for _ in range(samples):
        f()
      row[k] = (time.thread_time_ns()-start)/(samples*1000)
    times.append(row)
  report(name, times)


def params(block, k):
  wheel = round(3*math.sin(k/40.), 1)
  return {'v': 9. if block % 2 else 23., 'cmd': 1.15*wheel, 'wheel': wheel,
          'tq': 430. if 120 < k < 220 else 0., 'gw_req_angle': wheel}


def compare(tree, blocks):
  old, prior_cd = prior(tree, cc), prior(tree, cd)

  class Before(cc.CarController):
    create_canfd_msgs = old.CarController.create_canfd_msgs
    _gw_relayed = old.CarController._gw_relayed
    _letgo_lift = old.CarController._letgo_lift

  class After(cc.CarController):
    create_canfd_msgs = cc.CarController.create_canfd_msgs
    _gw_relayed = cc.CarController._gw_relayed
    _letgo_lift = cc.CarController._letgo_lift

  def sims():
    pair = Sim(), Sim()
    pair[0].cc.__class__ = Before
    pair[1].cc.__class__ = After
    return pair

  s = sims()
  model = mk_model()
  bench('preview-zero', (lambda: prior_cd._ModelFrame(model, 1).lane_preview(0.), lambda: cd._ModelFrame(model, 1).lane_preview(0.)), 600, blocks)
  cs = SimpleNamespace(gw_req_valid=True, gw_req_lvl2=2, gw_req_angle=1., steeringTorque=0., vEgo=20.)
  m = SimpleNamespace(gw_tx_hist=[1., 2., 3., 4.], wire_tx_hist=[1.]*4, rpf_tx_hist=[2.]*4, p145_kind=None,
                      mzc_bus_c=0, cc_q=0, la_q=0, pto_c=0, af_c=0, hlg_c=0)
  gw = (lambda: Before._gw_relayed(m, cs), lambda: After._gw_relayed(m, cs))
  bench('gw-hit', gw, 5000, blocks)
  cs.gw_req_angle = 6.
  bench('gw-miss', gw, 5000, blocks)
  states = [SimpleNamespace(desired_curvature=.01, curvature=0., VM=sim.cc.VM) for sim in s]
  bench('idle-hand', (lambda: prior_cd.Controls._hand_lane_gap(states[0], cs, .1, 0, False),
                      lambda: cd.Controls._hand_lane_gap(states[1], cs, .1, 0, False)), 3000, blocks)
  times = []
  for block in range(blocks+2):
    row = [0, 0]
    for k in range(500):
      kw = params(block, k)
      for which in ((0, 1) if k % 2 == 0 else (1, 0)):
        sim = s[which]
        start = time.thread_time_ns()
        sim.step(**kw)
        row[which] += time.thread_time_ns()-start
      if s[0].lkas_alt() != s[1].lkas_alt():
        raise ValueError(f'LKAS_ALT mismatch at {block}/{k}')
    times.append(np.array(row)/500000.)
  report('sim-step', times)
  # Count table lookups separately from the timed section. All inherited methods use cc globals.
  counts = []
  original = cc._interp
  for sim in sims():
    count = 0

    def lookup(*args, **kwargs):
      nonlocal count
      count += 1
      return original(*args, **kwargs)
    with patch.object(old, '_interp', lookup), patch.object(cc, '_interp', lookup):
      for block in (0, 1):
        for k in range(500):
          sim.step(**params(block, k))
    counts.append(count)
  print('carcontroller._interp calls in 1000 steps', *counts)


if __name__ == '__main__':
  p = argparse.ArgumentParser(description=__doc__)
  p.add_argument('baseline', type=Path)
  p.add_argument('--blocks', type=int, default=24)
  args = p.parse_args()
  if args.blocks < 1:
    p.error('positive block count required')
  compare(args.baseline.resolve(), args.blocks)
