"""Compare the complete steering chain on matched sensor histories at exposed intervention boundaries."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from copy import copy, deepcopy
from pathlib import Path
from types import MethodType

import numpy as np

from tools.i6nv3_bench.phase240_timing import simulate
from tools.i6nv3_bench.phase247_replay import chain, write_results
from tools.i6nv3_bench.phase253_stress import injection
from tools.i6nv3_bench.phase295_curves import KEYS, method_for
from tools.i6nv3_bench.phase298_handoff import EVENTS, HORIZON, assess, cases, snapshot
from tools.i6nv3_bench.phase307_wire import MessageLoop


def residual(a, b, wheel, event):
  """Separate the original exact comparison from a provisional one-count, two-tick screen."""
  row = assess(a, b, wheel)
  delta = abs(a[1:]-b[1:])
  changed = (delta > 1e-6).any(axis=1)
  driver = event in ('positive', 'negative')
  sign = {'positive': 1., 'negative': -1., 'left': 0., 'right': 0.}[event]

  def force(x):
    return (x[:, 0]-wheel)*x[:, 1]*x[:, 2]

  fa, fb = force(a), force(b)
  against = np.maximum(0., -sign*fb)-np.maximum(0., -sign*fa)
  extra = np.maximum(0., against[:, 1:]).max(axis=0)
  added = np.maximum(0., abs(fb[:, 1:])-abs(fa[:, 1:]))
  # Use the actual reference gain, even when near zero. Units are degrees times gain, never Nm.
  budget = .1*a[1:, 1] + .004*abs(a[1:, 0]-wheel[:, 1:]) + .0004
  step = abs(b[1]-b[0])-abs(a[1]-a[0])
  new_opposition = (sign*fa[:, 1:] >= -1e-6) & (sign*fb[:, 1:] < -1e-6)
  within = (delta[:, 0].max() <= .100001 and delta[:, 1].max() <= .004001 and not delta[:, 2].any()
            and step[0] <= .100001 and step[1] <= .004001 and changed.sum() <= 2 and row['last'] <= 10
            and not (added > budget+1e-6).any() and not new_opposition.any())
  row.update(peak_deg=delta[:, 0].max(), peak_gain=delta[:, 1].max(), oppose_ticks=int((extra > 1e-6).sum()),
             oppose_peak=extra.max(), oppose_area=extra.sum()*.01, new_opposition=int(new_opposition.any()),
             effort_peak=added.max(), late=int(changed[10:].sum()), driver=int(driver),
             within=int(within), clean=int(not changed.any() and not any(row[k] for k in ('angle_jump', 'gain_jump', 'effort_jump'))))
  return row


class Player:
  def __init__(self, mode):
    self.loop = MessageLoop()
    self.state, cd, _ = chain.rc.load_e184().mk_controls()
    self.state._preview_quiet = self.state._hand_quiet = 200
    if mode:
      self.state._anticipate = MethodType(method_for(cd, mode, [0]), self.state)

  def tick(self, i, frame, event):
    return self.loop.step(self.state, i, frame, event)[1]

  def fork(self):
    result = copy(self)
    # Frame cache entries use identity checks against a sentinel, even after a fork.
    unset = self.state._mf._UNSET
    result.state = deepcopy(self.state, {id(unset): unset})
    result.loop = copy(self.loop)
    result.loop.car = snapshot(self.loop.car)
    result.loop.rows = self.loop.rows[-1:]
    return result


def challenge(players, frames, i, pattern, event):
  clones = [player.fork() for player in players]
  traces = [[p.loop.rows[-1][-3:]] for p in players]
  for j in range(HORIZON):
    kw = injection(event, j, pattern)
    for player, trace in zip(clones, traces, strict=True):
      trace.append(player.tick(i+j, frames[i+j], kw))
  wheel = np.array([frame[1:3] for frame in frames[i-1:i+HORIZON]]).T
  return residual(*map(np.asarray, traces), wheel, event)


def run(job):
  case, lag, modes = job
  ref = MessageLoop()
  simulate(case, [(False, {})], lag, message_loop=ref)
  rows, counts = [], []
  for mode in modes:
    pair = Player(None), Player(mode)
    first = strongest = None
    distinct = 0
    key = dict(zip(KEYS, case, strict=True), mode=mode)
    history = []
    for i, frame in enumerate(ref.frames):
      a, b = [player.tick(i, frame, {}) for player in pair]
      if a != ref.rows[i][-3:]:
        raise ValueError('reference changed on held sensors')
      history.append((a, b))
      if i >= len(ref.frames)-HORIZON or not a[2] or a == b:
        continue
      distinct += 1
      distance = max(abs((a[0]-w)*a[1]-(b[0]-w)*b[1]*b[2]) for w in frame[1:3])
      if strongest is None or distance > strongest[0]:
        strongest = distance, i+1, [player.fork() for player in pair]
        if first is None:
          first = strongest
    counts.append({**key, 'changed': distinct})
    if first is not None:
      for i, players in {r[1]: r[2] for r in (first, strongest)}.items():
        check = [p.fork() for p in players]
        for k in range(i, i+HORIZON):
          if tuple(p.tick(k, ref.frames[k], {}) for p in check) != history[k]:
            raise ValueError('fork changed the unperturbed output')
        for pattern, event in EVENTS:
          result = challenge(players, ref.frames, i, pattern, event)
          rows.append({**key, 'index': i, 'pattern': pattern, 'event': event, **result})
  return counts, rows


if __name__ == '__main__':
  p = argparse.ArgumentParser(description=__doc__)
  p.add_argument('prefix')
  p.add_argument('--modes', nargs='+', default=['rearm', 'follow', 'quiet'])
  p.add_argument('--workers', type=int, default=2)
  args = p.parse_args()
  with ProcessPoolExecutor(args.workers) as pool:
    results = list(pool.map(run, ((c, lag, args.modes) for c, lag in cases())))
  write_results(Path(args.prefix+'-sites.csv'), [r for sites, _ in results for r in sites])
  write_results(Path(args.prefix+'-events.csv'), [r for _, events in results for r in events])
