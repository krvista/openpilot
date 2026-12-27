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


def s_integral(t, n, ramp, hold, peak):
  """Truncated powers for all three ramps of roadsim_cal.synthetic('s_curve'), relative to entry."""
  mid = ramp + hold
  end = 3 * ramp + 2 * hold

  def pos(offset):
    return np.maximum(t-offset, 0.)**n

  return (pos(0.) - pos(ramp) - pos(mid) + pos(mid+2*ramp) + pos(end) - pos(end+ramp)) * peak / ramp


def reduced_entry(shape, v, kp, peak):
  """Offline only. No extra delay if the preview contains both turn directions."""
  speed = v * 3.6
  if not (75. < speed < 115. and 0. < shape < 1. and peak >= .001 and np.isfinite(kp).all()):
    return shape
  if np.min(kp) < -.0002 and np.max(kp) > .0002:
    return shape
  change = np.max(np.abs(kp[10:] - kp[:-10])) / peak
  gradual = np.clip((.38 - change) / .13, 0., 1.)
  weight = min((speed - 75.) / 15., (115. - speed) / 15., 1.)
  return shape - .20 * weight * gradual * (shape * (1. - shape))**2 * 4.


S_METRICS = ('entry_ms', 'reverse_ms', 'rms_cm', 'peak_cm', 'jerk_rms', 'jerk_peak', 'reversals')


def s_metrics(x, peak, ramp, hold):
  t0 = 5. + 2 * ramp + hold
  idx = int(round(t0 * 100))
  k = x['k_car'] / peak
  sustained = np.convolve((k[idx-150:idx+200] <= 0.).astype(int), np.ones(10), mode='valid')
  crossings = np.flatnonzero(sustained == 10)
  if not len(crossings):
    raise ValueError('no sustained reversal')
  e = x['e'][350:] * 100
  jerk = np.diff((x['k_car'] * x['v']**2)[350:]) * 100
  delta = np.diff(x['wheel'][350::10])
  signs = np.sign(delta[abs(delta) > .1])
  return [abs(crossing(k, .5, ramp)), abs((crossings[0]-150)*10), np.sqrt(np.mean(e**2)), max(abs(e)),
          np.sqrt(np.mean(jerk**2)), max(abs(jerk)), np.count_nonzero(np.diff(signs))]


def simulate(case, variants=None, wheel_lag=None, *, wire_effect=None, speed_profile=None, message_loop=None, with_trace=False):
  speed, side, ensemble, ramp, seed, lat, scene = case
  _, cd, _ = replay_cc.load_e184().mk_controls()
  age = rs.model_params(ensemble, "none")["frame_age_s"]
  peak = side * min(.004, lat / (speed/3.6)**2)
  s_curve = scene == "s_curve"
  hold = 3.
  if s_curve:
    scenario = rs.synthetic("s_curve", v_kph=speed, T=10.+4*ramp+2*hold, pre_s=5., k=peak, ramp_s=ramp, hold_s=hold)
  else:
    scenario = rs.synthetic("curve", v_kph=speed, T=12., pre_s=5., k=peak, ramp_s=ramp)
  if speed_profile is not None:
    times = np.arange(len(scenario["v"])) * rs.DT
    kph = np.asarray(speed_profile(times), dtype=float)
    if kph.shape != times.shape or not np.isfinite(kph).all() or np.any(kph <= 0):
      raise ValueError('invalid speed trace')
    scenario["v"] = kph / 3.6
  xs = np.array(cd._LANE_X)

  def factory(params):
    state, _, _ = replay_cc.load_e184().mk_controls()
    state._preview_quiet = state._hand_quiet = 200
    state._rain_w_lane = float(scene == 'rain_gate')
    cs = NS(vEgo=speed/3.6, steeringTorque=0., steeringPressed=False, canValid=True)

    def step(o):
      cs.steeringAngleDeg = -o.wheel_deg  # RoadSim right-positive, vehicle sensor left-positive.
      if speed_profile is not None:
        cs.vEgo = o.v
      if o.new_frame:
        def integral(t, n):
          if s_curve:
            return s_integral(t, n, ramp, hold, peak)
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
        if message_loop is None:
          state._mf = cd._ModelFrame(model, o.t)
        else:
          state.sm["modelV2"] = model
          state.sm.logMonoTime["modelV2"] = model.timestampEof
      if message_loop is not None:
        return message_loop(state, o, params)
      lane = state._lane_center(state._mf, cs, o.k_action, True)
      lead = state._anticipate(state._mf, cs, o.k_action, True)
      cmd = o.k_action + lane + lead
      if wire_effect is not None:
        return cmd, (state._ant_add_deg, state._ant_firm, state._rain_w_lane)
      return cmd
    return step

  row = list(case)
  if variants is None:
    variants = [(key, {}) for key in ((False, True, "reduced") if s_curve else (False, True))]
  params = rs.params(**cal.PRESETS["CAL_G097" if seed >= 2 else "CAL_G1"])
  if (message_loop is not None or with_trace) and len(variants) != 1:
    raise ValueError('one controller per trajectory')
  if message_loop is not None:
    if wire_effect is not None or with_trace:
      raise ValueError('conflicting actuator models')
    wire_effect = message_loop.target
  if wheel_lag is not None:
    params["WHEEL_TAU_S"] = wheel_lag
  for index, (enabled, overrides) in enumerate(variants):
    entry = reduced_entry if enabled == 'reduced' else cd._progressive_entry
    with patch.multiple(cd, CURVE_PROGRESSIVE_ENTRY=bool(enabled), _progressive_entry=entry, **overrides):
      x = rs.simulate(scenario, params.copy(), controller=factory,
                      ens=ensemble, seed=seed, noise=seed != 0, wire_effect=wire_effect)
    if message_loop is not None:
      return x
    if s_curve:
      row.extend(s_metrics(x, peak, ramp, hold))
      continue
    if index == 0:
      reference = np.mean(x["wheel"][300:350]), np.mean(x["wheel"][900:1000])
    row.extend(metrics(x, peak, ramp, reference))
  return (x, row) if with_trace else row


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
  group.add_argument('--s-curve', action='store_true')
  args = parser.parse_args()
  labels = ('base_', 'p240_', 'reduced_') if args.s_curve else ('old_', 'new_')
  tests = (product((80, 90, 100, 110), (-1, 1), ("nominal", "lagged"), (1.8, 2.8), (4, 5), (1.4,), ("s_curve",))
           if args.s_curve else cases(args.holdout, args.validation))
  with ProcessPoolExecutor(2) as pool, open(args.csv, 'w', newline='') as dest:
    writer = csv.writer(dest)
    writer.writerow(['kph', 'side', 'ensemble', 'ramp', 'seed', 'lat', 'scene',
                     *(prefix + name for prefix in labels for name in (S_METRICS if args.s_curve else METRICS))])
    writer.writerows(pool.map(simulate, tests))
