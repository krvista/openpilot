"""Taper sensitivity in roadsim_cal. The true corridor stays centered on a straight road."""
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
  road = rs.synthetic("curve", v_kph=speed, T=10., pre_s=5., k=0., ramp_s=1.)
  xs = np.array(cd._LANE_X)
  change = 1.0 if holdout else .8
  size = (.15 if seed % 2 else .30) if holdout else (.20 if seed % 2 else .35)
  values = []
  for trial in ('reference', 'before', 'after'):
    def factory(params, trial=trial):
      state, _, _ = replay_cc.load_e184().mk_controls()
      state._preview_quiet = state._hand_quiet = 200
      cs = NS(vEgo=speed/3.6, steeringTorque=0., steeringPressed=False, canValid=True)

      def step(o):
        if o.new_frame:
          center = o.c0 + o.psi_lane * xs
          progress = np.clip((o.t + xs/o.v - 5.) / 2., 0., 1.)
          if kind == 'merge':
            width = 3.2
          else:
            width = 3.6 - change * progress if kind == 'entry' else (2.6 if holdout else 2.8) + change * progress
          weak = 3.5 <= o.t < 5.5
          shift = 0.
          if weak and trial != 'reference' and kind != 'symmetric':
            shift = size * np.clip(xs/(2*o.v), 0., 1.)
            if kind == 'entry':
              shift *= -1.
          lines = [NS(x=xs, y=center + s * (width/2 + (shift if side == s else 0.))) for s in (-1, 1)]
          prob = .68 if weak else .95
          model = NS(action=NS(desiredCurvature=o.k_action), position=NS(x=xs, y=center+o.plan_off),
                     laneLines=[None, *lines, None], laneLineProbs=[0., prob, prob, 0.], timestampEof=round((o.t+1)*1e9))
          state._mf = cd._ModelFrame(model, o.t)
        return o.k_action + state._lane_center(state._mf, cs, o.k_action, True)
      return step

    with patch.object(cd, 'LANE_TAPER_DAMP', trial == 'after'):
      x = rs.simulate(road, rs.params(**cal.PRESETS['CAL_G1' if seed < 3 else 'CAL_G097']), controller=factory,
                      ens=ensemble, seed=seed, noise=seed != 0)
    e = x['e'][350:] * 100.
    if trial == 'reference':
      reference = e
    else:
      values.append((np.sqrt(np.mean(e**2)), max(abs(e)), np.sqrt(np.mean((e-reference)**2))))
  return values


if __name__ == '__main__':
  parser = argparse.ArgumentParser(description=__doc__)
  parser.add_argument('--holdout', action='store_true')
  holdout = parser.parse_args().holdout
  speeds, seeds = ((47, 57, 75, 90), range(6, 10)) if holdout else ((50, 65, 80), range(6))
  with ProcessPoolExecutor(2) as pool:
    for kind in ('entry', 'exit', 'merge', 'symmetric'):
      cases = product([kind], speeds, (-1, 1), ('nominal', 'lagged'), seeds, [holdout])
      result = np.array(list(pool.map(simulate, cases)))
      diff = result[:, 1] - result[:, 0]
      print(kind, 'mean RMS, peak, RMS vs reference (cm)', result.mean(axis=0),
            'better', (diff < 0).sum(axis=0), 'worse', (diff > 0).sum(axis=0), 'max increase', diff.max(axis=0), flush=True)
