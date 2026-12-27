"""Offline closed-loop road test through the actual angle controller, Phase 182 and packed LKAS_ALT."""
import argparse
import math
from concurrent.futures import ProcessPoolExecutor
from itertools import product
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch

import numpy as np

from tools.i6nv3_bench.phase240_timing import crossing, simulate
from tools.i6nv3_bench.phase247_replay import chain, write_results
from tools.i6nv3_bench.phase295_curves import KEYS, SPEEDS, method_for
from tools.i6nv3_bench.phase298_handoff import cases, read
from tools.i6nv3_bench.phase302_logs import pto_stages


class MessageLoop:
  """Feed the decoded bus target back to the plant. No connection to a car."""
  def __init__(self, response=0.):
    if not 0. <= response <= 1.:
      raise ValueError('invalid gain sensitivity')
    self.response = response
    env = chain.rc.load_e184()
    self.car = env.Car()
    self.sas = 0.
    self.wheel_scale = None
    self.rows = []
    self.frames = []

  def __call__(self, state, o, params):
    i = len(self.rows)
    sm = state.sm
    if not i:
      self.wheel_scale = 1000.*float(np.interp(3.6*o.v, params['DEG_PER_K_KPH'], params['DEG_PER_K']))
      self.sas = o.wheel_deg*params['SAS_GAIN']
    else:
      self.sas += .01/(params['SAS_TAU_S']+.01)*(o.wheel_deg*params['SAS_GAIN']-self.sas)
    frame = (o.v, round(-self.sas, 1), round(-o.wheel_deg, 1), sm['modelV2'])
    self.frames.append(frame)
    return self.step(state, i, frame, {})

  def step(self, state, i, frame, event):
    speed, wheel, second, model = frame
    sm = state.sm
    sm['modelV2'] = model
    sm.logMonoTime['modelV2'] = model.timestampEof
    if not i:
      sm.alive = {'carStateSP': True, 'liveLocationKalman': False}
      sm.seen = dict(sm.alive)
      sm.recv_frame = {'liveLocationKalman': 0}
      sm['carStateSP'] = NS(rainWeight=0., mdpsZeroFastDeg=0., mdpsZeroCompDeg=0., mdpsZeroBusDeg=0.)
      sm['liveLocationKalman'] = NS(angularVelocityCalibrated=NS(value=[0., 0., 0.], valid=False))
    cc = self.car.cc
    sm.frame = i
    sp = sm['carStateSP']
    sp.handFlags, sp.steerGuardFlags = cc.hand_flags & 255, cc.guard_flags & 255
    sp.mdpsZeroBusDeg = float(cc.mdps_zero_bus_deg())
    cs = sm['carState']
    cs.vEgo, cs.steeringAngleDeg = speed, wheel
    cs.steeringTorque, cs.steeringPressed = event.get('tq', 0.), event.get('pressed', False)
    cs.leftBlinker, cs.rightBlinker = event.get('blinker', False), event.get('blinker_right', False)
    msg, _ = state.state_control()
    fade, firm, add, slip = chain.ccsp_fields(state)
    cmd = float(msg.actuators.steeringAngleDeg)
    if not msg.latActive or not math.isfinite(cmd) or state._model_nonfinite_frames:
      raise ValueError('invalid upstream command')
    self.car.step(v=speed, cmd=cmd, wheel=wheel, mdps_angle_2=second, **event,
                  cruise_enabled=True, can_valid=True, lane_prob_min=state._mf.lane_min_p,
                  press_fade_deg=fade, corner_ahead=firm, corner_ahead_add_deg=add,
                  slip_hold_side=slip, lane_avoid_withheld_deg=chain.ccsp_withheld(state),
                  lane_avoid_first=chain.ccsp_first(state), hand_gap_cdeg=chain.ccsp_gap(state))
    angle, gain, active = read(self.car)
    self.rows.append((add, cmd, *pto_stages(cc), angle, gain, active))
    return state.desired_curvature, (angle, gain, active)

  def target(self, _surrogate, wheel, parts):
    # This replaces RoadSim's proxy request. Only the plant dynamics follow the decoded command.
    angle, gain, active = parts
    if not active or gain <= 0.:
      return wheel
    return -angle + self.response*(1.-gain)*(wheel+angle)


def drive(case, lag, mode=None, response=0.):
  _, cd, _ = chain.rc.load_e184().mk_controls()
  count = [0]
  loop = MessageLoop(response)
  method = cd.Controls._anticipate if mode is None else method_for(cd, mode, count)
  with patch.object(cd.Controls, '_anticipate', method):
    result = simulate(case, [(False, {})], lag, message_loop=loop)
  rows = np.array(loop.rows)
  if len(rows) != len(result['wheel']) or not np.isfinite(rows).all():
    raise ValueError('incomplete bus history')
  if not all(np.isfinite(result[k]).all() for k in ('wheel', 'k_car', 'e')):
    raise ValueError('invalid trajectory')
  result['wheel_scale'] = loop.wheel_scale
  return result, rows, count[0]


def measure(case, x, straight):
  """Use the road and a matched zero-curvature drive, never a candidate-specific threshold."""
  v, side, _, ramp, _, load, scene = case
  peak = side*min(.004, load/(v/3.6)**2)
  wheel = x['wheel'] - straight['wheel']
  curvature = (x['k_car']-straight['k_car'])/peak
  if x['wheel_scale'] != straight['wheel_scale'] or np.any(straight['k_road'] != 0.):
    raise ValueError('invalid straight reference')
  onset = crossing(wheel/(x['wheel_scale']*peak), .15, ramp)
  mid = crossing(curvature, .5, ramp)
  bends = scene == 's_curve'
  region = slice(350, None if bends else 1000)
  err = 100*x['e'][region]
  jerk = np.diff((x['k_car']*x['v']**2)[region])*100
  result = {'onset': onset, 'mid': mid, 'rms': float(np.sqrt(np.mean(err**2))), 'peak': max(abs(err)), 'jerk': max(abs(jerk))}
  if bends:
    idx = int(round((8.+2*ramp)*100))
    sustain = np.convolve((curvature[idx-150:idx+200] <= 0.).astype(int), np.ones(10), mode='valid')
    turns = np.flatnonzero(sustain == 10)
    if not len(turns):
      raise ValueError('no reversal')
    result['reverse'] = 10*(turns[0]-150)
  else:
    result['reverse'] = ''
  return result


def compare(case, lag, modes, response):
  flat = (*case[:5], 0., case[6])
  straight, _, _ = drive(flat, lag, response=response)
  x, base, _ = drive(case, lag, response=response)
  ref = measure(case, x, straight)
  for mode in modes:
    y, trial, count = drive(case, lag, mode, response)
    alt = measure(case, y, straight)
    changed = (abs(trial[:, 5:]-base[:, 5:]) > 1e-6).any(axis=1)
    valid = (base[:, 2] == 1) & (trial[:, 2] == 1)
    prior = valid & (base[:, 3] != trial[:, 3])
    post = valid & (base[:, 3:5].sum(axis=1) != trial[:, 3:5].sum(axis=1))
    shift = base[:, 4] != trial[:, 4]
    angle = abs(base[:, 5]-trial[:, 5]) > .05
    if (not count and changed.any()) or (not changed.any() and ref != alt):
      raise ValueError('unexplained response')
    row = dict(zip(KEYS, case, strict=True))
    row.update(mode=mode, lag=lag, response=response, ticks=len(base), used=count, preview=(abs(base[:, 0]-trial[:, 0]) > 1e-7).sum(),
               command=(abs(base[:, 1]-trial[:, 1]) > 1e-6).sum(), before=prior.sum(), removed=(prior & shift & ~post).sum(),
               introduced=(~prior & shift & post).sum(), after_pto=post.sum(), later=(valid & (post != angle)).sum(),
               shifted=(base[:, 4] != 0).sum(), changed=changed.sum(),
               passive=(base[:, 7] == 0).sum(), active_delta=(base[:, 7] != trial[:, 7]).sum())
    row.update({'base_'+k: v for k, v in ref.items()})
    row.update({'trial_'+k: v for k, v in alt.items()})
    yield row


def validation_cases():
  # Disjoint ramps, loads, seeds and actuator lags. Swap the ramp order between the two model variants.
  for speed, side, model, bends in product(SPEEDS, (-1, 1), ('nominal', 'lagged'), (False, True)):
    slow = (model == 'lagged') != bends
    ramp, load, seed, lag = (3.15, .95, 24, .085) if slow else (1.45, 1.6, 25, .04)
    yield (speed, side, model, ramp, seed, load, 's_curve' if bends else 'clear'), lag


def run(job):
  return list(compare(*job))


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('output', type=Path)
  parser.add_argument('--modes', nargs='+', default=['rearm', 'follow', 'quiet'])
  parser.add_argument('--response', type=float, default=0.)
  parser.add_argument('--workers', type=int, default=2)
  parser.add_argument('--validation', action='store_true')
  args = parser.parse_args()
  if len(set(args.modes)) != len(args.modes):
    parser.error('duplicate mode')
  scenes = validation_cases() if args.validation else cases()
  with ProcessPoolExecutor(args.workers) as pool:
    jobs = ((c, lag, args.modes, args.response) for c, lag in scenes)
    write_results(args.output, [r for rows in pool.map(run, jobs) for r in rows])
