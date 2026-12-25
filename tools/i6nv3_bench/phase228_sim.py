"""Closed-loop sensitivity of lane and entry terms, with roadsim_cal's actuator model.
The model sees a constant-width lane except for a single boundary misread. No driver or CCNC firmware.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
from itertools import product
from types import SimpleNamespace as NS
from unittest.mock import patch

import numpy as np

from tools.i6nv3_bench import replay_cc
from tools.i6nv3_bench.roadsim_cal import cal, roadsim_cal as rs


def simulate(case):
  kind, speed, side, ensemble, seed, holdout = case
  _, cd, _ = replay_cc.load_e184().mk_controls()
  age = rs.model_params(ensemble, "none")["frame_age_s"]
  curve = kind == "curve"
  peak = side * min(.004, 1.6 / (speed/3.6)**2) if curve else 0.
  ramp = (1.0 if seed % 2 else 2.5) if holdout else 1.5
  width_step = (.25 if seed % 2 else .45) if holdout else .36
  scenario = rs.synthetic("curve", v_kph=speed, T=12., pre_s=5., k=peak, ramp_s=ramp)
  xs = np.array(cd._LANE_X)
  def factory(params):
    state, _, _ = replay_cc.load_e184().mk_controls()
    state._preview_quiet = state._hand_quiet = 200
    cs = NS(vEgo=speed/3.6, steeringTorque=0., steeringPressed=False, canValid=True)
    def step(o):
      if o.new_frame:
        # Integrate the same linear curvature ramp used by synthetic(). Small-angle spatial coordinates.
        def ramp_integral(t, n):
          return (np.maximum(t, 0.)**n - np.maximum(t-ramp, 0.)**n) * peak / ramp
        t = o.t - age - 5.
        psi = .5 * o.v * (ramp_integral(t + cd._PLAN_T_IDXS, 2) - ramp_integral(t, 2))
        y = o.c0 + o.psi_lane*xs + o.v**2 / 6 * (ramp_integral(t+xs/o.v, 3) - ramp_integral(t, 3)
                                                - 3 * xs/o.v * ramp_integral(t, 2))
        # One-frame outward jump every 0.6 s, comparable to the repeated openings on c7/41.
        jump = inject and kind == 'opening' and 500 <= round(o.t*100) < 850 and (round(o.t*100)-500) % 60 == 0
        prob = .68 if jump else .95
        lines = [NS(x=xs, y=y + sign*(1.8 + (width_step if jump and sign == side else 0.))) for sign in (-1, 1)]
        model = NS(action=NS(desiredCurvature=o.k_action), position=NS(x=xs, y=y+o.plan_off),
                   laneLines=[None,*lines,None], laneLineProbs=[0.,prob,prob,0.], orientation=NS(z=psi),
                   timestampEof=round((o.t+1)*1e9))
        state._mf = cd._ModelFrame(model, o.t)
      lane = state._lane_center(state._mf, cs, o.k_action, True)
      lead = state._anticipate(state._mf, cs, o.k_action, True)
      return o.k_action + lane + lead
    return step
  values = []
  reference = None
  for enabled, inject in ([(False, False)] if not curve else []) + [(False, True), (True, True)]:
    with patch.object(cd, 'LANE_OPENING_DAMP', enabled), patch.object(cd, 'CURVE_CONFIRMED_TIMING', enabled), \
         patch.object(cd, 'CURVE_PROGRESSIVE_ENTRY', False):
      x = rs.simulate(scenario, rs.params(**cal.PRESETS['CAL_G097' if holdout else 'CAL_G1']), controller=factory,
                      ens=ensemble, seed=seed, noise=seed != 0)
    error = x['e'][450:]
    if not inject:
      reference = error
      continue
    residual = error - reference if reference is not None else np.zeros_like(error)
    timing = 0.
    if curve:
      cross = np.flatnonzero((x['t'] >= 4) & (x['k_car'] * side >= .5*abs(peak)))
      timing = x['t'][cross[0]] - (5. + ramp/2) if len(cross) else np.nan
    values.append((np.sqrt(np.mean(error**2))*100, max(abs(error))*100, abs(timing)*1000,
                   np.std(np.diff(x['wheel'][450:]))*100, np.sqrt(np.mean(residual**2))*100))
  return values


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('--holdout', action='store_true')
  holdout = parser.parse_args().holdout
  speeds, seeds = ((55, 70, 85, 90), range(5, 10)) if holdout else ((50, 65, 80, 95), range(5))
  with ProcessPoolExecutor(2) as pool:
    for kind in ('opening', 'curve'):
      cases = list(product([kind], speeds, (-1, 1), ('nominal', 'lagged'), seeds, [holdout]))
      result = np.array(list(pool.map(simulate, cases)))
      print('better', (result[:,1] < result[:,0]).sum(axis=0), 'worse', (result[:,1] > result[:,0]).sum(axis=0))
      print(kind, 'mean [RMS cm, peak cm, abs midpoint ms, wheel rate std deg/s, RMS from clean cm]', result.mean(axis=0),
            'worst change', (result[:,1]-result[:,0]).max(axis=0), flush=True)
