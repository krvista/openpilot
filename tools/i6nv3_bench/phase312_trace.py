"""Reproduce the largest observed acute opposition and track gain changes through each message stage."""
import argparse
from contextlib import ExitStack
from pathlib import Path
from unittest.mock import patch

from tools.i6nv3_bench.phase240_timing import simulate
from tools.i6nv3_bench.phase247_replay import write_results
from tools.i6nv3_bench.phase253_stress import injection
from tools.i6nv3_bench.phase298_handoff import HORIZON, cases
from tools.i6nv3_bench.phase307_wire import MessageLoop
from tools.i6nv3_bench.phase309_events import Player

EVENT_TICK = 596
STAGES = ('_preturn_off_wire', '_pull_away_cut', '_press_floor', '_avoid_first_off_wire', '_hand_lane_gap_wire')


def observe(method, row, name):
  def call(*args, **kwargs):
    result = method(*args, **kwargs)
    row[name] = result[0]
    return result
  return call


def reproduce():
  (case, lag), = [(c, lag) for c, lag in cases() if c[0] == 129 and c[1] == 1 and c[2] == 'lagged' and c[-1] == 's_curve']
  reference = MessageLoop()
  simulate(case, [(False, {})], lag, message_loop=reference)
  players = {m: Player(None if m == 'stock' else m) for m in ('stock', 'quiet', 'margin')}
  for i, frame in enumerate(reference.frames[:EVENT_TICK+HORIZON]):
    event = injection('positive', i-EVENT_TICK, 'immediate')
    for mode, player in players.items():
      if i < EVENT_TICK-6:
        player.tick(i, frame, event)
        continue
      cc = player.loop.car.cc
      row = {'tick': i, 'mode': mode, 'sas': frame[1], 'mdps': frame[2], **dict.fromkeys(STAGES)}
      with ExitStack() as stack:
        for name in STAGES:
          stack.enter_context(patch.object(cc, name, observe(getattr(cc, name), row, name)))
        angle, gain, active = player.tick(i, frame, event)
      add, cmd, valid, before, shift, *_ = player.loop.rows[-1]
      row.update(add=add, cmd=cmd, before=before if valid else None, shift=shift, angle=angle, gain=gain, active=active,
                 cut=cc.pac_cut, floor=cc.pf_on)
      yield row


if __name__ == '__main__':
  p = argparse.ArgumentParser(description=__doc__)
  p.add_argument('output', type=Path)
  args = p.parse_args()
  write_results(args.output, list(reproduce()))
