"""Separate controller replay using the recorded request instead of a new controls trajectory."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from contextlib import nullcontext
from pathlib import Path

import numpy as np

from tools.i6nv3_bench.phase247_replay import chain, experiment, score, write_results


def wire(route, env, feed, zero):
  car = env.Car()
  outputs = []
  for i in range(route.n):
    kw, wiper, hod = route.inputs(i, env.GEAR)
    car.step(**kw, wiper_mode=wiper, hod_state=hod, can_valid=route.d['can_valid'][i],
             press_fade_deg=feed['cc_fade'][i], corner_ahead=feed['cc_corner'][i],
             corner_ahead_add_deg=feed['cc_corner_add'][i], slip_hold_side=int(feed['cc_slip'][i]),
             lane_avoid_withheld_deg=feed['cc_avoid_wh'][i], lane_avoid_first=feed['cc_af_pct'][i],
             mdps_zero_fast=zero[i])
    outputs.append((*chain.rc.lkas_alt(car.msgs), car.cc.driver_pressed))
  active, angle, gain, pressed = np.array(outputs).T
  return {'idx': np.arange(route.n), 'bus_on': active.astype(bool), 'bus': angle, 'gain': gain,
          'driver_pressed': pressed.astype(bool), 'cmd': route.d['cc_used']}


def compare(job):
  path, modes = job
  env = chain.rc.load_e184()
  route = chain.rc.Route(str(path), cmd='used', mdps='hold')
  feed = chain.rc.load_feed(route, 'auto')
  zero = chain.rc.mdps_zero_source(route, 'logged')
  rows, events = [], []
  for name in ('base', *modes):
    with nullcontext() if name == 'base' else experiment(name, chain):
      trial = wire(route, env, feed, zero)
    if name == 'base':
      base = trial
    summary, windows = score(route.d, base, trial)
    rows.append(dict(segment=path.stem, mode=name, **summary))
    events.extend(dict(segment=path.stem, mode=name, **w) for w in windows)
  return rows, events


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('output', type=Path)
  parser.add_argument('archives', type=Path, nargs='+')
  parser.add_argument('--modes', default='soft,both,follow,coast,rising')
  args = parser.parse_args()
  args.output.mkdir(exist_ok=True, parents=True)
  with ProcessPoolExecutor(3) as pool:
    results = list(pool.map(compare, [(p, args.modes.split(',')) for p in args.archives]))
  for idx, name in enumerate(('score', 'release')):
    write_results(args.output / (name + '.csv'), [r for pair in results for r in pair[idx]])
