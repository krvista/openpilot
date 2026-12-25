"""Compare Phase 233 and 240 entry timing on known road geometry, without a driver or real EPS."""
import argparse
import csv
from concurrent.futures import ProcessPoolExecutor
from itertools import product
from types import SimpleNamespace as NS
from unittest.mock import patch

import numpy as np

from tools.i6nv3_bench import replay_cc
from tools.i6nv3_bench.roadsim_cal import cal, roadsim_cal as rs

METRICS = ('wheel_ms', 'abs_wheel_ms', 'mid_ms', 'abs_mid_ms', 'rms_cm', 'peak_cm', 'rate_rms', 'rate_peak',
           'jerk_rms', 'jerk_peak', 'reversals', 'approach_rate', 'approach_jerk', 'fixed_wheel_ms')


def crossing(signal, fraction, ramp):
  """Signed offset to same fraction on road ramp. Require ten consecutive samples at 100 Hz."""
  above = signal[350:850] >= fraction
  start = np.flatnonzero(np.convolve(above.astype(int), np.ones(10), mode='valid') == 10)
  if not len(start):
    raise ValueError('no sustained crossing')
  return (start[0] + 350) * 10 - 5000 - ramp * 1000 * fraction


def metrics(x, peak, ramp, reference):
  wheel = x['wheel']
  base = np.mean(wheel[300:350])
  end = np.mean(wheel[900:1000])
  if abs(end - base) < .1:
    raise ValueError('unresolved wheel excursion')
  onset = crossing((wheel - base) / (end - base), .15, ramp)
  fixed = crossing((wheel - reference[0]) / (reference[1] - reference[0]), .15, ramp)
  mid = crossing(x['k_car'] / peak, .5, ramp)
  err = x['e'][350:1000] * 100
  rate = np.diff(wheel[350:1000]) * 100
  jerk = np.diff((x['k_car'] * x['v']**2)[350:1000]) * 100
  delta = np.diff(wheel[350:1000:10])
  sign = np.sign(delta[abs(delta) > .1])

  def rms(y):
    return np.sqrt(np.mean(y**2))

  return [onset, abs(onset), mid, abs(mid), rms(err), max(abs(err)), rms(rate), max(abs(rate)), rms(jerk),
          max(abs(jerk)), np.count_nonzero(np.diff(sign)), rms(rate[:150]), rms(jerk[:150]), fixed]


def simulate(case):
  speed, side, ensemble, ramp, seed, lat, scene = case
  _, cd, _ = replay_cc.load_e184().mk_controls()
  age = rs.model_params(ensemble, "none")["frame_age_s"]
  peak = side * min(.004, lat / (speed/3.6)**2)
  scenario = rs.synthetic("curve", v_kph=speed, T=12., pre_s=5., k=peak, ramp_s=ramp)
  xs = np.array(cd._LANE_X)

  def factory(params):
    state, _, _ = replay_cc.load_e184().mk_controls()
    state._preview_quiet = state._hand_quiet = 200
    state._rain_w_lane = float(scene == 'rain_gate')
    cs = NS(vEgo=speed/3.6, steeringTorque=0., steeringPressed=False, canValid=True)

    def step(o):
      if o.new_frame:
        def integral(t, n):
          return (np.maximum(t, 0.)**n - np.maximum(t-ramp, 0.)**n) * peak / ramp

        t = o.t - age - 5.
        psi = .5 * o.v * (integral(t + cd._PLAN_T_IDXS, 2) - integral(t, 2))
        y = o.c0 + o.psi_lane*xs + o.v**2 / 6 * (integral(t + xs/o.v, 3) - integral(t, 3)
                                                  - 3 * xs/o.v * integral(t, 2))
        prob = .62 if scene == 'weak' else .95
        width = 3.6 - .8 * np.clip(xs / (2. * o.v), 0., 1.) if scene == 'taper' else 3.6
        lines = [NS(x=xs, y=y + s * width/2) for s in (-1, 1)]
        model = NS(action=NS(desiredCurvature=o.k_action), position=NS(x=xs, y=y+o.plan_off),
                   laneLines=[None, *lines, None], laneLineProbs=[0., prob, prob, 0.], orientation=NS(z=psi),
                   timestampEof=round((o.t+1)*1e9))
        state._mf = cd._ModelFrame(model, o.t)
      lane = state._lane_center(state._mf, cs, o.k_action, True)
      lead = state._anticipate(state._mf, cs, o.k_action, True)
      return o.k_action + lane + lead
    return step

  row = list(case)
  for enabled in (False, True):
    with patch.object(cd, 'CURVE_PROGRESSIVE_ENTRY', enabled):
      x = rs.simulate(scenario, rs.params(**cal.PRESETS['CAL_G097' if seed >= 2 else 'CAL_G1']), controller=factory,
                      ens=ensemble, seed=seed, noise=seed != 0)
    if not enabled:
      reference = np.mean(x["wheel"][300:350]), np.mean(x["wheel"][900:1000])
    row.extend(metrics(x, peak, ramp, reference))
  return row


def cases(holdout, validation):
  if validation:
    yield from product((67, 73, 78, 83, 87), (-1, 1), ('nominal', 'lagged'), (1.8, 2.2, 3.2), (4, 5), (.95, 1.25), ('clear',))
  elif not holdout:
    yield from product((55, 65, 75, 85, 95), (-1, 1), ('nominal', 'lagged'), (1., 1.5, 2.5), (0, 1), (.65, 1.6), ('clear',))
  else:
    yield from product((40, 58, 64, 72, 82, 92, 98, 110), (-1, 1), ('nominal', 'lagged'), (1.2, 2., 2.8), (2, 3), (.85, 1.45), ('clear',))
    yield from product((65, 80, 95), (-1, 1), ('nominal', 'lagged'), (2.5,), (2, 3), (1.45,), ('weak', 'taper', 'rain_gate'))


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('csv')
  group = parser.add_mutually_exclusive_group()
  group.add_argument('--holdout', action='store_true')
  group.add_argument('--validation', action='store_true')
  args = parser.parse_args()
  with ProcessPoolExecutor(2) as pool, open(args.csv, 'w', newline='') as dest:
    writer = csv.writer(dest)
    writer.writerow(['kph', 'side', 'ensemble', 'ramp', 'seed', 'lat', 'scene',
                     *(prefix + name for prefix in ('old_', 'new_') for name in METRICS)])
    writer.writerows(pool.map(simulate, cases(args.holdout, args.validation)))
